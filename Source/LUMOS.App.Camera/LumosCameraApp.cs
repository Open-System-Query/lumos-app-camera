using System.Globalization;
using System.Runtime.InteropServices;
using System.Text;
using LUMOS.UI;
using LUMOS.Core;

using LUMOS.Sdk;
using static LUMOS.Sdk.V4l2Abi;
namespace LUMOS.App.Camera;

public sealed record V4l2CameraDevice(
    String DevicePath,
    String CardName,
    Boolean IsFrontFacing,
    Boolean IsMultiPlanar,
    CamssCameraEndpoint? CamssEndpoint);

/// <summary>
/// 100% Pure .NET 11 NativeAOT Pro Camera &amp; Lenses Application for LUMOS OS.
/// Drives V4L2 / CAMSS Media Controller &amp; CCS/SMIA++ sensors with:
/// - Non-blocking stale-frame V4L2 ring draining (&lt;35 ms glass-to-glass viewfinder latency)
/// - Subsampled high-FPS live viewfinder + full-resolution still &amp; 3x Smart Burst PNG capture
/// - Exact SMIA++/CCS rational analogue gain (m0/c0/m1/c1) + VBLANK/EXPOSURE + DIGITAL_GAIN + Shading Correction
/// - Concentric Pro Camera dials (WB, ISO, Shutter, EV, Zoom)
/// - Camera Lenses (Natural, Vivid, Nordic Noir, Warm Film, HDR Boost, Smart Burst 3x)
/// - Real 2D horizon level, live 32-bin luma histogram, tap-to-meter, and full Portrait/Landscape rotation.
/// </summary>
public sealed unsafe class LumosCameraApp : IDisposable
{
    private const Int32 BufferCount = 4;

    // Pro Dial IDs: 0=None, 1=WB, 2=ISO, 3=Shutter, 4=EV, 5=Zoom
    private const Int32 DialNone = 0;
    private const Int32 DialWb = 1;
    private const Int32 DialIso = 2;
    private const Int32 DialShutter = 3;
    private const Int32 DialEv = 4;
    private const Int32 DialZoom = 5;

    private static readonly Int32[] IsoSteps = [0, 64, 100, 200, 400, 800, 1600, 3200];
    private static readonly String[] IsoLabels = ["AUTO", "64", "100", "200", "400", "800", "1600", "3200"];

    // Shutter step denominators (0 = Auto, positive = 1/N sec, negative = |N| sec)
    private static readonly Double[] ShutterSecSteps = [0.0, 1.0 / 1000.0, 1.0 / 250.0, 1.0 / 125.0, 1.0 / 60.0, 1.0 / 30.0, 1.0 / 15.0, 1.0 / 4.0, 1.0];
    private static readonly String[] ShutterLabels = ["AUTO", "1/1000", "1/250", "1/125", "1/60", "1/30", "1/15", "1/4s", "1s"];

    private static readonly String[] WbLabels = ["AUTO", "Sun", "Cloud", "Lamp", "Fluor"];
    private static readonly Int32[] EvSteps = [-4, -3, -2, -1, 0, 1, 2, 3, 4];
    private static readonly String[] EvLabels = ["-2.0", "-1.5", "-1.0", "-0.5", "0.0", "+0.5", "+1.0", "+1.5", "+2.0"];
    private static readonly Single[] ZoomSteps = [1.0f, 1.5f, 2.0f, 2.5f, 3.0f, 4.0f];
    private static readonly String[] ZoomLabels = ["1.0×", "1.5×", "2.0×", "2.5×", "3.0×", "4.0×"];

    private readonly ILumosAppContext _rt;
    private readonly List<V4l2CameraDevice> _devices = [];
    private readonly Object _frameLock = new();

    private Boolean _isFrontCamera;
    private Boolean _isVideoMode;
    private Boolean _isRecording;
    private Int64 _recordStartMs;
    private Int32 _flashMode; // 0=Off, 1=Auto, 2=On, 3=Torch
    private Int32 _timerSec;  // 0, 3, 10
    private Int32 _timerCountdown;
    private Int64 _timerNextTickMs;
    private Boolean _showGrid = true;
    private Boolean _showLevel = true;
    private Boolean _showHistogram;
    private Int32 _aspectMode; // 0=4:3, 1=16:9, 2=1:1

    // Nokia Pro Camera & Lenses state
    private Int32 _activeDial = DialNone;
    private Boolean _lensesOpen;
    private CameraWhiteBalanceMode _wbMode = CameraWhiteBalanceMode.Auto;
    private CameraLensProfile _lensProfile = CameraLensProfile.Natural;
    private Int32 _isoStepIdx;     // 0 = Auto, 1..7 = manual ISO
    private Int32 _shutterStepIdx; // 0 = Auto, 1..8 = manual shutter
    private Int32 _evStep;         // -4..+4 (-2.0 .. +2.0 EV)
    private Int32 _zoomStepIdx;    // 0..5 (1.0x..4.0x)
    private Boolean _burstMode;

    // Tap-to-meter & focus bracket
    private Boolean _focusLocked;
    private Int32 _focusX = -1;
    private Int32 _focusY = -1;
    private Single _spotNormX = 0.5f;
    private Single _spotNormY = 0.5f;
    private Int64 _focusExpireMs;
    private Int64 _shutterFlashExpireMs;
    private String _lastCapturePath = String.Empty;
    private RgbaImage? _lastCaptureThumb;
    private String _statusBanner = String.Empty;
    private Int64 _statusBannerExpireMs;
    private Int32 _ambientLux = 180;
    private Single _horizonDeg;
    private Int64 _lastMeterMs;
    private Boolean _cciBusReady;
    private String _streamDiag = String.Empty;

    // Live V4L2 stream state (4-buffer ping-pong MMAP ring)
    private Int32 _v4lFd = -1;
    private Boolean _streamIsMplane;
    private readonly Byte*[] _mapPtrs = new Byte*[BufferCount];
    private readonly UInt32[] _mapLens = new UInt32[BufferCount];
    private Int32 _mappedCount;
    private UInt32 _streamW;
    private UInt32 _streamH;
    private UInt32 _streamFmt;
    private UInt32 _streamBpl;
    private String _activePixelArrayDev = String.Empty;
    private String _activeStreamSummary = String.Empty;
    private Thread? _captureThread;
    private volatile Boolean _stopStream;
    private RgbaImage? _liveFrame;
    private Int32[] _liveHistogram = new Int32[32];
    private volatile Boolean _hasNewFrame;
    private Int64 _liveFrameCount;
    private Int64 _fpsWindowStartMs;
    private Int32 _fpsWindowFrames;
    private Single _liveFps;

    // Full-resolution still / Smart Burst capture request processed directly on next fresh V4L2 frame
    private volatile Int32 _pendingFullResCaptures;
    private Int32 _burstShotIndex;
    private Int32 _burstTotalShots;
    private String _burstPrefix = String.Empty;
    private Int64 _lastCaptureDoneMs;

    // Exact SMIA++/CCS Hardware Exposure, VBLANK, Analogue Gain (m0/c0/m1/c1) & Digital Gain state
    private Double _awbR = 1.48;
    private Double _awbB = 1.38;
    private Double _digitalBoost = 1.25;
    private Boolean _hasExpCtrl;
    private Int32 _expMin;
    private Int32 _expMax;
    private Int32 _expCur;
    private Boolean _hasVblankCtrl;
    private Int32 _vblankMin;
    private Int32 _vblankMax;
    private Int32 _vblankDef;
    private Int32 _vblankCur;
    private Double _lineTimeSec = 0.000018;
    private Boolean _hasGainCtrl;
    private Int32 _gainMin;
    private Int32 _gainMax;
    private Int32 _gainCur;
    private Boolean _hasAgCoeffs;
    private Int32 _agM0 = 1;
    private Int32 _agC0;
    private Int32 _agM1;
    private Int32 _agC1 = 16;
    private Double _currentLinearGain = 2.0;
    private Boolean _hasDgainCtrl;
    private Int32 _dgainMin;
    private Int32 _dgainMax;
    private Int32 _dgainDef = 256;
    private Int32 _dgainCur = 256;
    private Int32 _aeTick;
    private Int32 _reportedIso = 100;
    private Double _reportedShutterSec = 1.0 / 60.0;
    private volatile Boolean _manualDirty;

    public Boolean NeedsPeriodicTick =>
        _v4lFd >= 0 ||
        _timerCountdown > 0 ||
        _isRecording ||
        _showLevel ||
        _shutterFlashExpireMs > Environment.TickCount64 ||
        _focusExpireMs > Environment.TickCount64 ||
        _statusBannerExpireMs > Environment.TickCount64;

    public Boolean ConsumeNewFrame()
    {
        if (!_hasNewFrame) return false;
        _hasNewFrame = false;
        return true;
    }

    public LumosCameraApp(ILumosAppContext rt)
    {
        _rt = rt;
        ProbeHardwareCapabilities();
        LoadLatestPhotoThumb();
        StartActiveCameraStream();
    }

    private void ProbeHardwareCapabilities()
    {
        _devices.Clear();
        _cciBusReady = Directory.Exists("/sys/bus/i2c/devices/i2c-0");

        if (!OperatingSystem.IsLinux())
        {
            return;
        }

        List<CamssCameraEndpoint> camssEndpoints = _rt.Camera.DiscoverEndpoints();
        for (Int32 i = 0; i < camssEndpoints.Count; i++)
        {
            CamssCameraEndpoint ep = camssEndpoints[i];
            _devices.Add(new V4l2CameraDevice(
                DevicePath: ep.VideoDevicePath,
                CardName: ep.DisplayName,
                IsFrontFacing: ep.IsFrontFacing,
                IsMultiPlanar: true,
                CamssEndpoint: ep));
        }

        if (_devices.Count > 0)
        {
            return;
        }

        for (Int32 i = 0; i < 16; i++)
        {
            String dev = $"/dev/video{i}";
            if (!File.Exists(dev)) continue;
            Int32 fd = NativeLinuxInterop.Open(dev, NativeLinuxInterop.O_RDWR | NativeLinuxInterop.O_NONBLOCK);
            if (fd < 0) continue;
            try
            {
                V4l2Abi.V4l2Capability cap = default;
                if (NativeLinuxInterop.Ioctl(fd, V4l2Abi.VIDIOC_QUERYCAP, &cap) >= 0)
                {
                    UInt32 caps = cap.DeviceCaps != 0 ? cap.DeviceCaps : cap.Capabilities;
                    Boolean isMp = (caps & V4l2Abi.V4L2_CAP_VIDEO_CAPTURE_MPLANE) != 0;
                    Boolean isSp = (caps & V4l2Abi.V4L2_CAP_VIDEO_CAPTURE) != 0;
                    if ((isSp || isMp) && (caps & V4l2Abi.V4L2_CAP_STREAMING) != 0)
                    {
                        String card = ReadFixedAscii(cap.Card, 32);
                        Boolean isFront = card.Contains("front", StringComparison.OrdinalIgnoreCase) ||
                                          card.Contains("ffc", StringComparison.OrdinalIgnoreCase) ||
                                          card.Contains("secondary", StringComparison.OrdinalIgnoreCase) ||
                                          _devices.Count == 1;
                        _devices.Add(new V4l2CameraDevice(
                            DevicePath: dev,
                            CardName: String.IsNullOrWhiteSpace(card) ? $"Camera {_devices.Count + 1}" : card,
                            IsFrontFacing: isFront,
                            IsMultiPlanar: isMp && !isSp,
                            CamssEndpoint: null));
                    }
                }
            }
            finally
            {
                NativeLinuxInterop.Close(fd);
            }
        }
    }

    private static String ReadFixedAscii(Byte* buf, Int32 maxLen)
    {
        Int32 len = 0;
        while (len < maxLen && buf[len] != 0) len++;
        return Encoding.ASCII.GetString(new ReadOnlySpan<Byte>(buf, len)).Trim();
    }

    private void ApplyTorchHardware(Boolean on)
    {
        _rt.Camera.SetTorch(on, levelPct: 75);
    }

    private void StartActiveCameraStream()
    {
        StopActiveCameraStream();
        lock (_frameLock)
        {
            _liveFrame = null;
        }

        _liveFrameCount = 0;
        _fpsWindowStartMs = Environment.TickCount64;
        _fpsWindowFrames = 0;
        _liveFps = 0.0f;
        _awbR = _isFrontCamera ? 1.44 : 1.56;
        _awbB = _isFrontCamera ? 1.38 : 1.44;
        _digitalBoost = 1.25;
        _aeTick = 0;
        _pendingFullResCaptures = 0;
        _activeStreamSummary = String.Empty;

        if (!_rt.System.Permissions.IsGranted("camera", LumosPermission.HardwareCamera))
        {
            return;
        }

        if (_devices.Count == 0)
        {
            ProbeHardwareCapabilities();
        }

        V4l2CameraDevice? target = SelectDevice(_isFrontCamera);
        if (target is null)
        {
            _streamDiag = "No active V4L2/CAMSS camera endpoint found";
            return;
        }

        // Brief settle when toggling lenses sharing CCI I2C bus 0
        Thread.Sleep(60);

        String videoPath = target.DevicePath;
        Boolean useMplane = target.IsMultiPlanar;
        UInt32 width = 640;
        UInt32 height = 480;
        UInt32 pixFmt = V4l2Abi.V4L2_PIX_FMT_YUYV;
        UInt32 bpl = 0;

        if (target.CamssEndpoint is not null)
        {
            CamssConfiguredPipeline? cfg = _rt.Camera.ConfigurePipeline(target.CamssEndpoint, out String diag);
            if (cfg is null)
            {
                _streamDiag = diag;
                return;
            }

            videoPath = cfg.VideoDevicePath;
            useMplane = cfg.IsMultiPlanar;
            width = cfg.Width;
            height = cfg.Height;
            pixFmt = cfg.PixelFormat;
            bpl = cfg.BytesPerLine;
            _activePixelArrayDev = cfg.PixelArrayDevPath;
            _activeStreamSummary = cfg.Summary;
            InitSensorAeControls(cfg.PixelArrayDevPath, width, height);
        }
        else
        {
            _activePixelArrayDev = String.Empty;
        }

        Int32 fd = NativeLinuxInterop.Open(videoPath, NativeLinuxInterop.O_RDWR | NativeLinuxInterop.O_NONBLOCK);
        if (fd < 0)
        {
            _streamDiag = $"Could not open {videoPath}";
            return;
        }

        UInt32 bufType = useMplane
            ? V4l2Abi.V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE
            : V4l2Abi.V4L2_BUF_TYPE_VIDEO_CAPTURE;

        try
        {
            V4l2Abi.V4l2Format fmt = default;
            fmt.Type = bufType;
            if (useMplane)
            {
                fmt.PixMp.Width = width;
                fmt.PixMp.Height = height;
                fmt.PixMp.PixelFormat = pixFmt;
                fmt.PixMp.Field = V4l2Abi.V4L2_FIELD_NONE;
                fmt.PixMp.NumPlanes = 1;
            }
            else
            {
                fmt.Pix.Width = width;
                fmt.Pix.Height = height;
                fmt.Pix.PixelFormat = pixFmt;
                fmt.Pix.Field = V4l2Abi.V4L2_FIELD_NONE;
            }

            if (NativeLinuxInterop.Ioctl(fd, V4l2Abi.VIDIOC_S_FMT, &fmt) < 0)
            {
                _streamDiag = $"VIDIOC_S_FMT failed on {videoPath}";
                NativeLinuxInterop.Close(fd);
                return;
            }

            if (useMplane)
            {
                width = fmt.PixMp.Width;
                height = fmt.PixMp.Height;
                pixFmt = fmt.PixMp.PixelFormat;
                bpl = fmt.PixMp.Plane0.BytesPerLine;
            }
            else
            {
                width = fmt.Pix.Width;
                height = fmt.Pix.Height;
                pixFmt = fmt.Pix.PixelFormat;
                bpl = fmt.Pix.BytesPerLine;
            }

            V4l2Abi.V4l2RequestBuffers req = default;
            req.Count = BufferCount;
            req.Type = bufType;
            req.Memory = V4l2Abi.V4L2_MEMORY_MMAP;
            if (NativeLinuxInterop.Ioctl(fd, V4l2Abi.VIDIOC_REQBUFS, &req) < 0 || req.Count == 0)
            {
                _streamDiag = $"VIDIOC_REQBUFS failed on {videoPath}";
                NativeLinuxInterop.Close(fd);
                return;
            }

            Int32 allocCount = (Int32)Math.Min(req.Count, (UInt32)BufferCount);
            _mappedCount = 0;

            for (Int32 i = 0; i < allocCount; i++)
            {
                V4l2Abi.V4l2Plane plane = default;
                V4l2Abi.V4l2Buffer32 qbuf = default;
                qbuf.Index = (UInt32)i;
                qbuf.Type = bufType;
                qbuf.Memory = V4l2Abi.V4L2_MEMORY_MMAP;
                if (useMplane)
                {
                    qbuf.MemOffsetOrPlanesPtr = (UInt32)(UIntPtr)(&plane);
                    qbuf.Length = 1;
                }

                if (NativeLinuxInterop.Ioctl(fd, V4l2Abi.VIDIOC_QUERYBUF_32, &qbuf) < 0)
                {
                    CleanupPartialMaps(fd);
                    _streamDiag = $"VIDIOC_QUERYBUF[{i}] failed";
                    return;
                }

                UInt32 len = useMplane ? plane.Length : qbuf.Length;
                IntPtr memOff = useMplane ? (IntPtr)plane.MemOffsetOrUserPtr : (IntPtr)qbuf.MemOffsetOrPlanesPtr;
                if (len == 0)
                {
                    CleanupPartialMaps(fd);
                    _streamDiag = $"Zero buffer length for buf[{i}]";
                    return;
                }

                void* mapped = NativeLinuxInterop.Mmap(
                    null,
                    (UIntPtr)len,
                    NativeLinuxInterop.PROT_READ | NativeLinuxInterop.PROT_WRITE,
                    NativeLinuxInterop.MAP_SHARED,
                    fd,
                    memOff);
                if (mapped == null || mapped == (void*)-1)
                {
                    CleanupPartialMaps(fd);
                    _streamDiag = $"mmap failed for buf[{i}]";
                    return;
                }

                _mapPtrs[i] = (Byte*)mapped;
                _mapLens[i] = len;
                _mappedCount = i + 1;

                if (NativeLinuxInterop.Ioctl(fd, V4l2Abi.VIDIOC_QBUF_32, &qbuf) < 0)
                {
                    CleanupPartialMaps(fd);
                    _streamDiag = $"VIDIOC_QBUF[{i}] failed";
                    return;
                }
            }

            _rt.Camera.AppendCameraLog($"  CALL STREAMON: {videoPath} {width}x{height} {_rt.Camera.FourCcToString(pixFmt)} bpl={bpl} bufs={_mappedCount}");
            if (NativeLinuxInterop.Ioctl(fd, V4l2Abi.VIDIOC_STREAMON, &bufType) < 0)
            {
                Int32 err = Marshal.GetLastPInvokeError();
                CleanupPartialMaps(fd);
                _streamDiag = $"VIDIOC_STREAMON failed on {videoPath} (errno={err})";
                _rt.Camera.AppendCameraLog($"  ERR: {_streamDiag}");
                return;
            }

            _rt.Camera.AppendCameraLog($"  OK STREAMON: {videoPath} {width}x{height} {_rt.Camera.FourCcToString(pixFmt)} bpl={bpl} bufs={_mappedCount}");
            _v4lFd = fd;
            _streamIsMplane = useMplane;
            _streamW = width;
            _streamH = height;
            _streamFmt = pixFmt;
            _streamBpl = bpl;
            _streamDiag = String.Empty;
            _stopStream = false;

            _captureThread = new Thread(V4l2CaptureLoop)
            {
                IsBackground = true,
                Name = "lumos-v4l2-cam"
            };
            _captureThread.Start();
        }
        catch (Exception ex)
        {
            CleanupPartialMaps(fd);
            _streamDiag = ex.Message;
        }
    }

    private void InitSensorAeControls(String pixelArrayDev, UInt32 activeW, UInt32 activeH)
    {
        StringBuilder sb = new();
        sb.Append($"  CCS CTRLS ({pixelArrayDev}):");

        // Enable on-sensor lens shading correction to prevent corner color cast & vignetting
        Boolean lscOk = _rt.Camera.TrySetControl(pixelArrayDev, V4l2Abi.V4L2_CID_CCS_SHADING_CORRECTION, 1);
        sb.Append($" lsc={(lscOk ? "on" : "n/a")}");

        // Query VBLANK (controls frame length -> unlocks longer real integration time!)
        _hasVblankCtrl = _rt.Camera.TryQueryControl(pixelArrayDev, V4l2Abi.V4L2_CID_VBLANK, out _vblankMin, out _vblankMax, out _vblankDef);
        if (_hasVblankCtrl)
        {
            _vblankCur = _vblankDef;
            _rt.Camera.TryGetControl(pixelArrayDev, V4l2Abi.V4L2_CID_VBLANK, out _vblankCur);
            sb.Append($" vblank=[{_vblankMin}..{_vblankMax} cur={_vblankCur}]");
        }

        // Estimate accurate sensor line period in seconds (for real shutter speed calculation & readout)
        Double baseFps = _isFrontCamera ? 20.0 : 30.0;
        Int32 baseFll = (Int32)activeH + Math.Max(32, _vblankDef);
        _lineTimeSec = 1.0 / (baseFps * Math.Max(256, baseFll));
        if (_rt.Camera.TryGetControl(pixelArrayDev, V4l2Abi.V4L2_CID_HBLANK, out Int32 hblank) &&
            _rt.Camera.TryGetControl(pixelArrayDev, V4l2Abi.V4L2_CID_PIXEL_RATE, out Int32 pixRate) &&
            pixRate > 1_000_000)
        {
            _lineTimeSec = ((Double)activeW + Math.Max(0, hblank)) / pixRate;
        }

        sb.Append($" lineUs={_lineTimeSec * 1_000_000.0:F2}");

        // Query EXPOSURE
        _hasExpCtrl = _rt.Camera.TryQueryControl(pixelArrayDev, V4l2Abi.V4L2_CID_EXPOSURE, out _expMin, out _expMax, out Int32 expDef);
        if (_hasExpCtrl)
        {
            // Start bright and responsive indoors (~82% of current frame-rate max exposure)
            _expCur = Math.Clamp(Math.Max(expDef, _expMin + (((_expMax - _expMin) * 82) / 100)), _expMin, _expMax);
            _rt.Camera.TrySetControl(pixelArrayDev, V4l2Abi.V4L2_CID_EXPOSURE, _expCur);
            _reportedShutterSec = Math.Max(0.0001, _expCur * _lineTimeSec);
            sb.Append($" exp=[{_expMin}..{_expMax} set={_expCur}]");
        }

        // Query SMIA++/CCS exact rational analogue gain coefficients: gain = (m0*x + c0) / (m1*x + c1)
        _hasAgCoeffs =
            _rt.Camera.TryGetControl(pixelArrayDev, V4l2Abi.V4L2_CID_CCS_ANALOGUE_GAIN_M0, out _agM0) &&
            _rt.Camera.TryGetControl(pixelArrayDev, V4l2Abi.V4L2_CID_CCS_ANALOGUE_GAIN_C0, out _agC0) &&
            _rt.Camera.TryGetControl(pixelArrayDev, V4l2Abi.V4L2_CID_CCS_ANALOGUE_GAIN_M1, out _agM1) &&
            _rt.Camera.TryGetControl(pixelArrayDev, V4l2Abi.V4L2_CID_CCS_ANALOGUE_GAIN_C1, out _agC1);

        _hasGainCtrl = _rt.Camera.TryQueryControl(pixelArrayDev, V4l2Abi.V4L2_CID_ANALOGUE_GAIN, out _gainMin, out _gainMax, out Int32 gainDef);
        if (_hasGainCtrl)
        {
            // Start at crisp 3.0x analogue gain (~ISO 200) for clean indoor brightness on frame #1
            _currentLinearGain = 3.0;
            _gainCur = _hasAgCoeffs
                ? _rt.Camera.GainToAnalogueCode(_currentLinearGain, _agM0, _agC0, _agM1, _agC1, _gainMin, _gainMax)
                : Math.Clamp(Math.Max(gainDef, _gainMin + (((_gainMax - _gainMin) * 45) / 100)), _gainMin, _gainMax);
            _rt.Camera.TrySetControl(pixelArrayDev, V4l2Abi.V4L2_CID_ANALOGUE_GAIN, _gainCur);
            if (_hasAgCoeffs)
            {
                _currentLinearGain = _rt.Camera.AnalogueCodeToGain(_gainCur, _agM0, _agC0, _agM1, _agC1);
            }

            sb.Append($" again=[{_gainMin}..{_gainMax} set={_gainCur} g={_currentLinearGain:F2}x");
            if (_hasAgCoeffs)
            {
                sb.Append($" m0={_agM0} c0={_agC0} m1={_agM1} c1={_agC1}");
            }

            sb.Append(']');
        }

        // Query on-sensor hardware DIGITAL_GAIN (typically 256 = 1.0x)
        _hasDgainCtrl = _rt.Camera.TryQueryControl(pixelArrayDev, V4l2Abi.V4L2_CID_DIGITAL_GAIN, out _dgainMin, out _dgainMax, out _dgainDef);
        if (_hasDgainCtrl)
        {
            _dgainCur = Math.Clamp(_dgainDef > 0 ? _dgainDef : _dgainMin, _dgainMin, _dgainMax);
            _rt.Camera.TrySetControl(pixelArrayDev, V4l2Abi.V4L2_CID_DIGITAL_GAIN, _dgainCur);
            sb.Append($" dgain=[{_dgainMin}..{_dgainMax} def={_dgainDef}]");
        }

        UpdateReportedExposureTelemetry();
        _rt.Camera.AppendCameraLog(sb.ToString());
        ApplyManualProOverrides();
    }

    private void SetSensorAnalogueAndDigitalGain(Double targetTotalGain)
    {
        Double clampedTotal = Math.Clamp(targetTotalGain, 1.0, 48.0);
        Double achievedHwGain = 1.0;

        if (_hasGainCtrl)
        {
            Double maxAnalogGain = _hasAgCoeffs
                ? Math.Max(
                    _rt.Camera.AnalogueCodeToGain(_gainMin, _agM0, _agC0, _agM1, _agC1),
                    _rt.Camera.AnalogueCodeToGain(_gainMax, _agM0, _agC0, _agM1, _agC1))
                : 12.0;

            Double targetAnalog = Math.Clamp(clampedTotal, 1.0, Math.Max(1.0, maxAnalogGain));
            Int32 nextCode = _hasAgCoeffs
                ? _rt.Camera.GainToAnalogueCode(targetAnalog, _agM0, _agC0, _agM1, _agC1, _gainMin, _gainMax)
                : Math.Clamp(_gainMin + (Int32)Math.Round(((targetAnalog - 1.0) / Math.Max(1.0, maxAnalogGain - 1.0)) * (_gainMax - _gainMin)), _gainMin, _gainMax);

            if (nextCode != _gainCur)
            {
                _gainCur = nextCode;
                _rt.Camera.TrySetControl(_activePixelArrayDev, V4l2Abi.V4L2_CID_ANALOGUE_GAIN, _gainCur);
            }

            achievedHwGain = _hasAgCoeffs
                ? _rt.Camera.AnalogueCodeToGain(_gainCur, _agM0, _agC0, _agM1, _agC1)
                : targetAnalog;
        }

        // Spill remaining gain cleanly into on-sensor hardware DIGITAL_GAIN (up to 2.5x)
        Double rem = clampedTotal / Math.Max(1.0, achievedHwGain);
        if (_hasDgainCtrl && _dgainDef > 0)
        {
            Double targetDg = Math.Clamp(rem, 1.0, 2.5);
            Int32 nextDg = Math.Clamp((Int32)Math.Round(_dgainDef * targetDg), _dgainMin, _dgainMax);
            if (nextDg != _dgainCur)
            {
                _dgainCur = nextDg;
                _rt.Camera.TrySetControl(_activePixelArrayDev, V4l2Abi.V4L2_CID_DIGITAL_GAIN, _dgainCur);
            }

            Double actualDg = (Double)_dgainCur / Math.Max(1, _dgainDef);
            achievedHwGain *= Math.Max(1.0, actualDg);
            rem = clampedTotal / Math.Max(1.0, achievedHwGain);
        }

        _currentLinearGain = achievedHwGain;
        // Smooth software headroom (1.0x..3.2x) guarantees clean indoor visibility even in dim rooms
        _digitalBoost = Math.Clamp(rem, 0.75, 3.20);
        UpdateReportedExposureTelemetry();
    }

    private void SetSensorShutterSeconds(Double targetSec)
    {
        if (!_hasExpCtrl || String.IsNullOrEmpty(_activePixelArrayDev))
        {
            return;
        }

        Double clampedSec = Math.Clamp(targetSec, 0.0002, 1.25);
        Int32 desiredLines = Math.Max(_expMin, (Int32)Math.Round(clampedSec / Math.Max(1e-7, _lineTimeSec)));

        // Extend VBLANK dynamically when longer exposure requires more frame lines
        if (_hasVblankCtrl)
        {
            Int32 neededVblank = Math.Clamp(Math.Max(_vblankDef, (desiredLines + 24) - (Int32)_streamH), _vblankMin, _vblankMax);
            if (Math.Abs(neededVblank - _vblankCur) >= 8)
            {
                _vblankCur = neededVblank;
                if (_rt.Camera.TrySetControl(_activePixelArrayDev, V4l2Abi.V4L2_CID_VBLANK, _vblankCur))
                {
                    // Re-query updated EXPOSURE max from CCS after VBLANK change!
                    _rt.Camera.TryQueryControl(_activePixelArrayDev, V4l2Abi.V4L2_CID_EXPOSURE, out _expMin, out _expMax, out _);
                }
            }
        }

        Int32 nextExp = Math.Clamp(desiredLines, _expMin, _expMax);
        if (nextExp != _expCur)
        {
            _expCur = nextExp;
            _rt.Camera.TrySetControl(_activePixelArrayDev, V4l2Abi.V4L2_CID_EXPOSURE, _expCur);
        }

        UpdateReportedExposureTelemetry();
    }

    private void ApplyManualProOverrides()
    {
        if (String.IsNullOrEmpty(_activePixelArrayDev))
        {
            return;
        }

        if (_shutterStepIdx > 0 && _shutterStepIdx < ShutterSecSteps.Length)
        {
            SetSensorShutterSeconds(ShutterSecSteps[_shutterStepIdx]);
        }

        if (_isoStepIdx > 0 && _isoStepIdx < IsoSteps.Length)
        {
            Double baseIso = _isFrontCamera ? 100.0 : 64.0;
            Double targetGain = Math.Max(1.0, IsoSteps[_isoStepIdx] / baseIso);
            SetSensorAnalogueAndDigitalGain(targetGain);
        }

        if (_isoStepIdx > 0 && _shutterStepIdx > 0)
        {
            // Fully manual mode: EV slider acts as gentle ±1.5 EV fine brightness trim
            _digitalBoost = Math.Clamp(_digitalBoost * Math.Pow(1.22, _evStep), 0.45, 4.0);
        }
    }

    private void AdjustSensorAutoExposure(CamssFrameMetrics m)
    {
        if (_manualDirty)
        {
            _manualDirty = false;
            ApplyManualProOverrides();
            return;
        }

        if (String.IsNullOrEmpty(_activePixelArrayDev) || (!_hasExpCtrl && !_hasGainCtrl))
        {
            return;
        }

        Boolean manualIso = _isoStepIdx > 0;
        Boolean manualShutter = _shutterStepIdx > 0;
        if (manualIso && manualShutter)
        {
            return;
        }

        _aeTick++;
        if ((_aeTick % 3) != 0)
        {
            return;
        }

        // Blend spot meter (60%) when focus bracket was tapped, otherwise whole-frame luma (70%) + spot (30%)
        Boolean spotActive = _focusExpireMs > Environment.TickCount64 ||
                             MathF.Abs(_spotNormX - 0.5f) > 0.08f || MathF.Abs(_spotNormY - 0.5f) > 0.08f;
        Double meteredRaw = spotActive
            ? (m.SpotLuma10 * 0.65) + (m.MeanLuma10 * 0.35)
            : (m.MeanLuma10 * 0.72) + (m.SpotLuma10 * 0.28);

        // Effective brightness after current digitalBoost
        Double effectiveLuma = meteredRaw * _digitalBoost;
        // Target mid-gray in linear 10-bit (~220 linear -> ~132 sRGB, bright & crisp indoors!)
        Double target = 218.0 * Math.Pow(1.28, _evStep);
        if (Math.Abs(effectiveLuma - target) < 20.0)
        {
            return;
        }

        Double ratio = Math.Clamp(target / Math.Max(effectiveLuma, 3.5), 0.55, 2.25);
        Double stepFactor = 1.0 + ((ratio - 1.0) * 0.55);

        // Compute total exposure value product (shutterSec * totalGain)
        Double curShutter = Math.Max(0.0002, _expCur * _lineTimeSec);
        Double curTotalGain = Math.Max(1.0, _currentLinearGain * _digitalBoost);
        Double desiredProduct = curShutter * curTotalGain * stepFactor;

        if (!manualShutter && !manualIso)
        {
            // Priority 1: Keep shutter fast up to 1/30s (max 1/15s in low light for sharp handheld shots)
            // Priority 2: Ramp clean hardware analogue gain up to ~8x
            // Priority 3: Extend VBLANK shutter up to 1/12s + hardware digital gain / mild boost in dim rooms
            Double targetShutter;
            Double targetGain;
            if (desiredProduct <= 1.0 / 30.0)
            {
                targetShutter = Math.Clamp(desiredProduct, 0.0004, 1.0 / 30.0);
                targetGain = 1.0;
            }
            else if (desiredProduct <= (1.0 / 30.0) * 8.0)
            {
                targetShutter = 1.0 / 30.0;
                targetGain = desiredProduct / targetShutter;
            }
            else
            {
                targetShutter = Math.Clamp(desiredProduct / 8.0, 1.0 / 30.0, 1.0 / 12.0);
                targetGain = desiredProduct / targetShutter;
            }

            SetSensorShutterSeconds(targetShutter);
            SetSensorAnalogueAndDigitalGain(targetGain);
        }
        else if (!manualShutter)
        {
            Double targetShutter = Math.Clamp(curShutter * stepFactor, 0.0003, 0.5);
            SetSensorShutterSeconds(targetShutter);
        }
        else
        {
            Double targetGain = Math.Clamp(curTotalGain * stepFactor, 1.0, 40.0);
            SetSensorAnalogueAndDigitalGain(targetGain);
        }
    }

    private void UpdateReportedExposureTelemetry()
    {
        Double baseIso = _isFrontCamera ? 100.0 : 64.0;
        Int32 rawIso = (Int32)Math.Round(baseIso * Math.Max(1.0, _currentLinearGain * _digitalBoost));
        _reportedIso = Math.Clamp(((rawIso + 5) / 10) * 10, 64, 6400);
        _reportedShutterSec = Math.Max(0.0002, _expCur * _lineTimeSec);
    }

    private Int32 GetSensorRotationDeg()
    {
        DisplayOrientation ori = _rt.Display.Canvas.Orientation;
        if (_isFrontCamera)
        {
            // Proven directly on RM-940 Skype_HD live capture (live_cam_front_v23.png):
            // Portrait0 = 270 deg + mirrorX, LandscapeLeft90 = 0 deg + mirrorX, LandscapeRight270 = 180 deg + mirrorX.
            return ori switch
            {
                DisplayOrientation.LandscapeLeft90 => 0,
                DisplayOrientation.LandscapeRight270 => 180,
                _ => 270
            };
        }

        // RM-940 Rear ST-Karma (0x10) has factory FlipMirror=1 (rotation=<180> in board registry/DT).
        // Adding 180 deg to the natural landscape sensor orientation puts Portrait0 at 270 deg CW,
        // LandscapeLeft90 (earpiece LEFT, shutter TOP) at 180 deg, and LandscapeRight270 at 0 deg.
        return ori switch
        {
            DisplayOrientation.LandscapeLeft90 => 180,
            DisplayOrientation.LandscapeRight270 => 0,
            _ => 270
        };
    }

    private void CleanupPartialMaps(Int32 fd)
    {
        for (Int32 i = 0; i < _mappedCount; i++)
        {
            if (_mapPtrs[i] != null)
            {
                NativeLinuxInterop.Munmap(_mapPtrs[i], (UIntPtr)_mapLens[i]);
                _mapPtrs[i] = null;
                _mapLens[i] = 0;
            }
        }

        _mappedCount = 0;
        if (fd >= 0)
        {
            NativeLinuxInterop.Close(fd);
        }
    }

    private void V4l2CaptureLoop()
    {
        UInt32 bufType = _streamIsMplane
            ? V4l2Abi.V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE
            : V4l2Abi.V4L2_BUF_TYPE_VIDEO_CAPTURE;

        NativeLinuxInterop.PollFd pfd = new() { Fd = _v4lFd, Events = NativeLinuxInterop.POLLIN };
        while (!_stopStream && _v4lFd >= 0)
        {
            Int32 pr = NativeLinuxInterop.Poll(&pfd, (UIntPtr)1, 80);
            if (pr <= 0) continue;

            // Ultra-low-latency stale-frame drain: dequeue ALL ready buffers non-blockingly,
            // immediately re-queue older buffers, and decode ONLY the freshest frame!
            V4l2Abi.V4l2Plane latestPlane = default;
            V4l2Abi.V4l2Buffer32 latestBuf = default;
            Boolean haveLatest = false;

            for (Int32 drain = 0; drain < BufferCount; drain++)
            {
                V4l2Abi.V4l2Plane plane = default;
                V4l2Abi.V4l2Buffer32 buf = default;
                buf.Type = bufType;
                buf.Memory = V4l2Abi.V4L2_MEMORY_MMAP;
                if (_streamIsMplane)
                {
                    buf.MemOffsetOrPlanesPtr = (UInt32)(UIntPtr)(&plane);
                    buf.Length = 1;
                }

                if (NativeLinuxInterop.Ioctl(_v4lFd, V4l2Abi.VIDIOC_DQBUF_32, &buf) < 0)
                {
                    break;
                }

                if (haveLatest)
                {
                    // Return stale frame immediately without spending CPU decoding it
                    V4l2Abi.V4l2Plane prevPlane = latestPlane;
                    V4l2Abi.V4l2Buffer32 prevBuf = latestBuf;
                    if (_streamIsMplane)
                    {
                        prevBuf.MemOffsetOrPlanesPtr = (UInt32)(UIntPtr)(&prevPlane);
                        prevBuf.Length = 1;
                    }

                    NativeLinuxInterop.Ioctl(_v4lFd, V4l2Abi.VIDIOC_QBUF_32, &prevBuf);
                }

                latestPlane = plane;
                latestBuf = buf;
                haveLatest = true;
            }

            if (!haveLatest)
            {
                continue;
            }

            Int32 idx = (Int32)latestBuf.Index;
            if (idx >= 0 && idx < _mappedCount && _mapPtrs[idx] != null)
            {
                Int32 rotDeg = GetSensorRotationDeg();
                Single zoom = ZoomSteps[Math.Clamp(_zoomStepIdx, 0, ZoomSteps.Length - 1)];
                CameraWhiteBalanceMode wb = _wbMode;
                CameraLensProfile lens = _lensProfile;
                Boolean wantFullRes = _pendingFullResCaptures > 0;
                // Subsample 2x quads on large 2688x1856 Rear viewfinder (~12 ms -> 28-30 FPS!),
                // and decode full 1:1 quads (1344x928 Rear / 640x480 Front) when snapping photos!
                Int32 vfStep = (!wantFullRes && _streamW >= 2000) ? 2 : 1;

                RgbaImage? decoded;
                CamssFrameMetrics? metrics = null;
                if (_rt.Camera.IsBayerFormat(_streamFmt))
                {
                    decoded = _rt.Camera.DecodeBayerToRgba(
                        _mapPtrs[idx],
                        (Int32)_streamW,
                        (Int32)_streamH,
                        (Int32)_streamBpl,
                        _streamFmt,
                        rotCwDeg: rotDeg,
                        mirrorX: _isFrontCamera,
                        stepQuads: vfStep,
                        zoomFactor: zoom,
                        digitalBoost: _digitalBoost,
                        wbMode: wb,
                        lensProfile: lens,
                        spotNormX: _spotNormX,
                        spotNormY: _spotNormY,
                        ref _awbR,
                        ref _awbB,
                        out CamssFrameMetrics m);
                    metrics = m;
                    AdjustSensorAutoExposure(m);
                }
                else
                {
                    decoded = DecodeNonBayerV4l2Frame(_mapPtrs[idx], (Int32)_streamW, (Int32)_streamH, _streamFmt, mirrorX: _isFrontCamera, _evStep);
                }

                if (decoded is not null)
                {
                    if (wantFullRes)
                    {
                        SaveCapturedStillFromStream(decoded);
                    }

                    lock (_frameLock)
                    {
                        _liveFrame = decoded;
                        if (metrics is not null)
                        {
                            _liveHistogram = metrics.Histogram32;
                        }
                    }

                    _liveFrameCount++;
                    _fpsWindowFrames++;
                    Int64 nowMs = Environment.TickCount64;
                    if (nowMs - _fpsWindowStartMs >= 1000)
                    {
                        _liveFps = (_fpsWindowFrames * 1000.0f) / Math.Max(1L, nowMs - _fpsWindowStartMs);
                        _fpsWindowFrames = 0;
                        _fpsWindowStartMs = nowMs;
                    }

                    if ((_liveFrameCount == 1 || _liveFrameCount == 25) && metrics is not null)
                    {
                        _rt.Camera.AppendCameraLog(
                            $"  OK FRAME #{_liveFrameCount}: {decoded.Width}x{decoded.Height} front={_isFrontCamera} rot={rotDeg} " +
                            $"luma={metrics.MeanLuma10:F1} rgb=({metrics.AvgR:F1},{metrics.AvgG:F1},{metrics.AvgB:F1}) " +
                            $"awb=({_awbR:F2},{_awbB:F2}) boost={_digitalBoost:F2} exp={_expCur} ag={_gainCur}({_currentLinearGain:F2}x) iso={_reportedIso}");
                    }

                    _hasNewFrame = true;
                }
            }

            if (_streamIsMplane)
            {
                latestBuf.MemOffsetOrPlanesPtr = (UInt32)(UIntPtr)(&latestPlane);
                latestBuf.Length = 1;
            }

            NativeLinuxInterop.Ioctl(_v4lFd, V4l2Abi.VIDIOC_QBUF_32, &latestBuf);
        }
    }

    private void SaveCapturedStillFromStream(RgbaImage fullImg)
    {
        Int64 now = Environment.TickCount64;
        if (_burstTotalShots > 1 && now - _lastCaptureDoneMs < 110)
        {
            return;
        }

        _lastCaptureDoneMs = now;
        _burstShotIndex++;
        String tag = _isFrontCamera ? "FRONT" : "REAR";
        String suffix = _burstTotalShots > 1 ? $"_B{_burstShotIndex}" : String.Empty;
        String outPath = $"/data/lumos/Photos/IMG_{_burstPrefix}_{tag}{suffix}.png";

        if (FramebufferCanvas.SavePng(outPath, fullImg))
        {
            _lastCapturePath = outPath;
            _lastCaptureThumb = FramebufferCanvas.LoadPngScaled(outPath, _rt.Display.Canvas.Sc(48), _rt.Display.Canvas.Sc(48), uniformFill: true);
            LumosTimelineStore.AppendEvent("photos", "Photos", "Photo saved", Path.GetFileName(outPath));
            if (_burstTotalShots > 1)
            {
                ShowBanner($"Smart Burst {_burstShotIndex}/{_burstTotalShots}: {fullImg.Width}×{fullImg.Height}");
            }
            else
            {
                ShowBanner($"Saved {Path.GetFileName(outPath)} ({fullImg.Width}×{fullImg.Height})");
            }
        }
        else
        {
            ShowBanner("Could not save photo");
        }

        if (_pendingFullResCaptures > 0)
        {
            _pendingFullResCaptures--;
        }
    }

    private static RgbaImage? DecodeNonBayerV4l2Frame(Byte* src, Int32 w, Int32 h, UInt32 fmt, Boolean mirrorX, Int32 evStep)
    {
        if (src == null || w <= 0 || h <= 0 || w > 4096 || h > 4096) return null;
        UInt32[] pixels = new UInt32[w * h];
        Int32 evBias = evStep * 14;

        if (fmt == V4l2Abi.V4L2_PIX_FMT_YUYV || fmt == V4l2Abi.V4L2_PIX_FMT_UYVY)
        {
            Boolean isUyvy = fmt == V4l2Abi.V4L2_PIX_FMT_UYVY;
            for (Int32 y = 0; y < h; y++)
            {
                Byte* row = src + (y * w * 2);
                Int32 dRow = y * w;
                for (Int32 x = 0; x + 1 < w; x += 2)
                {
                    Int32 y0 = isUyvy ? row[(x * 2) + 1] : row[x * 2];
                    Int32 u = (isUyvy ? row[x * 2] : row[(x * 2) + 1]) - 128;
                    Int32 y1 = isUyvy ? row[(x * 2) + 3] : row[(x * 2) + 2];
                    Int32 v = (isUyvy ? row[(x * 2) + 2] : row[(x * 2) + 3]) - 128;

                    Int32 dx0 = mirrorX ? (w - 1 - x) : x;
                    Int32 dx1 = mirrorX ? (w - 2 - x) : (x + 1);
                    pixels[dRow + dx0] = YuvToArgb(y0 + evBias, u, v);
                    pixels[dRow + dx1] = YuvToArgb(y1 + evBias, u, v);
                }
            }

            return new RgbaImage(w, h, pixels);
        }

        if (fmt == V4l2Abi.V4L2_PIX_FMT_RGB24 || fmt == V4l2Abi.V4L2_PIX_FMT_BGR24)
        {
            Boolean bgr = fmt == V4l2Abi.V4L2_PIX_FMT_BGR24;
            for (Int32 y = 0; y < h; y++)
            {
                Byte* row = src + (y * w * 3);
                Int32 dRow = y * w;
                for (Int32 x = 0; x < w; x++)
                {
                    Int32 r = Math.Clamp((bgr ? row[(x * 3) + 2] : row[x * 3]) + evBias, 0, 255);
                    Int32 g = Math.Clamp(row[(x * 3) + 1] + evBias, 0, 255);
                    Int32 b = Math.Clamp((bgr ? row[x * 3] : row[(x * 3) + 2]) + evBias, 0, 255);
                    Int32 dx = mirrorX ? (w - 1 - x) : x;
                    pixels[dRow + dx] = 0xFF000000U | ((UInt32)r << 16) | ((UInt32)g << 8) | (UInt32)b;
                }
            }

            return new RgbaImage(w, h, pixels);
        }

        return null;
    }

    private static UInt32 YuvToArgb(Int32 y, Int32 u, Int32 v)
    {
        Int32 c = y - 16;
        Int32 r = Math.Clamp(((298 * c) + (409 * v) + 128) >> 8, 0, 255);
        Int32 g = Math.Clamp(((298 * c) - (100 * u) - (208 * v) + 128) >> 8, 0, 255);
        Int32 b = Math.Clamp(((298 * c) + (516 * u) + 128) >> 8, 0, 255);
        return 0xFF000000U | ((UInt32)r << 16) | ((UInt32)g << 8) | (UInt32)b;
    }

    private void StopActiveCameraStream()
    {
        _stopStream = true;
        if (_captureThread is not null && _captureThread.IsAlive)
        {
            try { _captureThread.Join(400); } catch { }
        }

        _captureThread = null;
        if (_v4lFd >= 0)
        {
            UInt32 bufType = _streamIsMplane
                ? V4l2Abi.V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE
                : V4l2Abi.V4L2_BUF_TYPE_VIDEO_CAPTURE;
            NativeLinuxInterop.Ioctl(_v4lFd, V4l2Abi.VIDIOC_STREAMOFF, &bufType);
            CleanupPartialMaps(_v4lFd);
            _v4lFd = -1;
        }
    }

    private V4l2CameraDevice? SelectDevice(Boolean front)
    {
        for (Int32 i = 0; i < _devices.Count; i++)
        {
            if (_devices[i].IsFrontFacing == front) return _devices[i];
        }

        return _devices.Count > 0 ? _devices[0] : null;
    }

    public void Tick()
    {
        Int64 now = Environment.TickCount64;
        if (now - _lastMeterMs >= 160)
        {
            _lastMeterMs = now;
            if ((now & 512) == 0)
            {
                _ambientLux = LumosHardwareSensors.ReadAmbientLux(_ambientLux);
            }

            if (_showLevel)
            {
                LumosHardwareSensors.KeepBackgroundAccelAlive();
                AccelReading snap = LumosHardwareSensors.GetCachedAccel();
                if (snap.HasAccel)
                {
                    Single targetAngle = _rt.Display.Canvas.Orientation switch
                    {
                        DisplayOrientation.LandscapeLeft90 => (Single)(Math.Atan2(-snap.AccelY, -snap.AccelX) * (180.0 / Math.PI)),
                        DisplayOrientation.LandscapeRight270 => (Single)(Math.Atan2(snap.AccelY, snap.AccelX) * (180.0 / Math.PI)),
                        _ => (Single)(Math.Atan2(snap.AccelX, -snap.AccelY) * (180.0 / Math.PI))
                    };
                    Single prevDeg = _horizonDeg;
                    _horizonDeg += (Math.Clamp(targetAngle, -45.0f, 45.0f) - _horizonDeg) * 0.35f;
                    if (MathF.Abs(_horizonDeg - prevDeg) >= 0.25f)
                    {
                        _hasNewFrame = true;
                    }
                }
            }
        }

        if (_isRecording ||
            (_shutterFlashExpireMs > 0 && now >= _shutterFlashExpireMs) ||
            (_focusExpireMs > 0 && now >= _focusExpireMs) ||
            (_statusBannerExpireMs > 0 && now >= _statusBannerExpireMs))
        {
            if (_shutterFlashExpireMs > 0 && now >= _shutterFlashExpireMs) _shutterFlashExpireMs = 0;
            if (_focusExpireMs > 0 && now >= _focusExpireMs) { _focusExpireMs = 0; _focusLocked = false; }
            if (_statusBannerExpireMs > 0 && now >= _statusBannerExpireMs) { _statusBannerExpireMs = 0; _statusBanner = String.Empty; }
            _hasNewFrame = true;
        }

        if (_timerCountdown > 0 && now >= _timerNextTickMs)
        {
            _timerCountdown--;
            _hasNewFrame = true;
            if (_timerCountdown == 0)
            {
                ExecuteCaptureNow();
            }
            else
            {
                _timerNextTickMs = now + 1000;
            }
        }
    }

    public void TriggerHardwareFocus()
    {
        _focusLocked = true;
        _focusX = _rt.Display.Canvas.Width / 2;
        _focusY = _rt.Display.Canvas.Height / 2;
        _spotNormX = 0.5f;
        _spotNormY = 0.5f;
        _focusExpireMs = Environment.TickCount64 + 1600;
    }

    public void TriggerShutter()
    {
        if (!_rt.System.Permissions.IsGranted("camera", LumosPermission.HardwareCamera))
        {
            return;
        }

        if (_isVideoMode)
        {
            _isRecording = !_isRecording;
            if (_isRecording)
            {
                _recordStartMs = Environment.TickCount64;
                ShowBanner(_v4lFd >= 0 ? "Recording" : "Camera is not ready yet");
            }
            else
            {
                ShowBanner("Recording stopped");
            }

            return;
        }

        if (_timerSec > 0 && _timerCountdown == 0)
        {
            _timerCountdown = _timerSec;
            _timerNextTickMs = Environment.TickCount64 + 1000;
            return;
        }

        ExecuteCaptureNow();
    }

    private void ExecuteCaptureNow()
    {
        if (!_rt.System.Permissions.IsGranted("camera", LumosPermission.StorageMedia))
        {
            ShowBanner("Media storage permission required to save photos");
            return;
        }

        _shutterFlashExpireMs = Environment.TickCount64 + 140;
        if (!_isFrontCamera && (_flashMode == 2 || (_flashMode == 1 && _ambientLux < 80)))
        {
            _rt.Camera.PulseCameraFlash(180);
            Thread.Sleep(50);
        }

        if (_v4lFd >= 0 && _rt.Camera.IsBayerFormat(_streamFmt))
        {
            _burstPrefix = DateTime.Now.ToString("yyyyMMdd_HHmmss", CultureInfo.InvariantCulture);
            _burstShotIndex = 0;
            _burstTotalShots = _burstMode ? 3 : 1;
            _lastCaptureDoneMs = 0;
            _pendingFullResCaptures = _burstTotalShots;
            if (_burstMode)
            {
                ShowBanner("Capturing Smart Burst (3 full-res shots)...");
            }

            return;
        }

        RgbaImage? toSave = null;
        lock (_frameLock)
        {
            if (_liveFrame is not null)
            {
                toSave = FramebufferCanvas.CloneImage(_liveFrame);
            }
        }

        if (toSave is null)
        {
            ShowBanner(String.IsNullOrEmpty(_streamDiag)
                ? "Waiting for first camera frame..."
                : _streamDiag);
            return;
        }

        String ts = DateTime.Now.ToString("yyyyMMdd_HHmmss", CultureInfo.InvariantCulture);
        String tag = _isFrontCamera ? "FRONT" : "REAR";
        String outPath = $"/data/lumos/Photos/IMG_{ts}_{tag}.png";
        if (FramebufferCanvas.SavePng(outPath, toSave))
        {
            _lastCapturePath = outPath;
            _lastCaptureThumb = FramebufferCanvas.LoadPngScaled(outPath, _rt.Display.Canvas.Sc(48), _rt.Display.Canvas.Sc(48), uniformFill: true);
            LumosTimelineStore.AppendEvent("photos", "Photos", "Photo saved", Path.GetFileName(outPath));
            ShowBanner($"Saved {Path.GetFileName(outPath)}");
        }
        else
        {
            ShowBanner("Could not save photo");
        }
    }

    private void ShowBanner(String text)
    {
        _statusBanner = text;
        _statusBannerExpireMs = Environment.TickCount64 + 2600;
    }

    private void LoadLatestPhotoThumb()
    {
        try
        {
            Int32 sz = _rt.Display.Canvas.Sc(48);
            if (Directory.Exists("/data/lumos/Photos"))
            {
                String[] files = Directory.GetFiles("/data/lumos/Photos", "*.png");
                if (files.Length > 0)
                {
                    Array.Sort(files, (a, b) => File.GetLastWriteTimeUtc(b).CompareTo(File.GetLastWriteTimeUtc(a)));
                    _lastCapturePath = files[0];
                    _lastCaptureThumb = FramebufferCanvas.LoadPngScaled(files[0], sz, sz, uniformFill: true);
                    return;
                }
            }

            const String sample = "/opt/lumos/images/magazine_photos_tile.png";
            if (File.Exists(sample))
            {
                _lastCapturePath = sample;
                _lastCaptureThumb = FramebufferCanvas.LoadPngScaled(sample, sz, sz, uniformFill: true);
            }
        }
        catch { }
    }

    private static String FormatShutterShort(Double sec)
    {
        if (sec >= 0.85) return $"{sec:F0}s";
        if (sec >= 0.20) return $"1/{Math.Max(1, (Int32)Math.Round(1.0 / sec))}";
        Int32 denom = Math.Clamp((Int32)Math.Round(1.0 / Math.Max(0.0001, sec)), 4, 4000);
        return $"1/{denom}";
    }

    private static String LensName(CameraLensProfile p) => p switch
    {
        CameraLensProfile.Vivid => "Vivid",
        CameraLensProfile.NordicNoir => "Nordic Noir",
        CameraLensProfile.WarmFilm => "Warm Film",
        CameraLensProfile.HdrBoost => "HDR Boost",
        _ => "Natural"
    };

    private static String LensTagline(CameraLensProfile p) => p switch
    {
        CameraLensProfile.Vivid => "Rich color & crisp micro-contrast",
        CameraLensProfile.NordicNoir => "High-contrast Nordic monochrome",
        CameraLensProfile.WarmFilm => "Golden analog editorial warmth",
        CameraLensProfile.HdrBoost => "Shadow lift & wide dynamic range",
        _ => "True-to-life natural color tone"
    };

    public void Render(FramebufferCanvas fb, List<HitBox> hits, LiteTheme th, Int32 barH, Int32 navH)
    {
        fb.FillRect(0, 0, fb.Width, fb.Height, FramebufferCanvas.Hex(0x05070B));

        if (!_rt.System.Permissions.IsGranted("camera", LumosPermission.HardwareCamera))
        {
            Int32 permPad = LumuiChrome.PagePad(fb);
            Int32 fw = fb.Width - (permPad * 2);
            Int32 by = barH + fb.Sc(14);
            fb.FillRect(permPad, by, fw, fb.Sc(128), FramebufferCanvas.Hex(0x141820));
            fb.FillRect(permPad, by, fb.Sc(4), fb.Sc(128), th.Danger);
            fb.DrawText(permPad + fb.Sc(16), by + fb.Sc(34), "Camera access disabled", fb.Sc(18), 2, FramebufferCanvas.Hex(0xFFFFFF), fw - fb.Sc(32));
            fb.DrawText(permPad + fb.Sc(16), by + fb.Sc(62), "Enable camera permission in Settings → Permissions.", fb.Sc(12), 0, FramebufferCanvas.Hex(0x9BA3B2), fw - fb.Sc(32));
            LumuiChrome.DrawIconLabelButton(fb, hits, permPad + fb.Sc(16), by + fb.Sc(80), fb.Sc(178), fb.Sc(38), th.Accent, 0, FramebufferCanvas.Hex(0xFFFFFF), LumuiDesignTokens.Glyphs.Shield, 3, "Open permissions", LiteAction.PermJumpSettings);
            return;
        }

        Boolean land = fb.IsLandscape;
        Int32 vfX, vfY, vfW, vfH;
        Int32 rightDeckW = land ? fb.Sc(106) : 0;
        Int32 leftProW = land ? fb.Sc(74) : 0;
        Int32 topBarH = land ? fb.Sc(46) : fb.Sc(48);
        Int32 botDeckH = land ? 0 : fb.Sc(188);

        if (land)
        {
            Int32 availW = Math.Max(fb.Sc(220), fb.Width - leftProW - rightDeckW);
            Int32 availH = Math.Max(fb.Sc(180), fb.Height - barH - navH - topBarH);
            vfH = availH;
            vfW = _aspectMode switch
            {
                2 => Math.Min(availW, availH),
                1 => availW,
                _ => Math.Min(availW, (availH * 4) / 3)
            };
            vfX = leftProW + ((availW - vfW) / 2);
            vfY = barH + topBarH;
        }
        else
        {
            Int32 vfTop = barH + topBarH;
            Int32 vfMaxH = Math.Max(fb.Sc(220), fb.Height - navH - botDeckH - vfTop);
            vfW = fb.Width;
            vfH = _aspectMode switch
            {
                2 => Math.Min(vfW, vfMaxH),
                1 => vfMaxH,
                _ => Math.Min(vfMaxH, (vfW * 4) / 3)
            };
            vfX = 0;
            vfY = vfTop + ((vfMaxH - vfH) / 2);
        }

        // 1. Live Zero-Allocation Viewfinder Surface
        RgbaImage? frameCopy;
        Int32[] histCopy;
        lock (_frameLock)
        {
            frameCopy = _liveFrame;
            histCopy = _liveHistogram;
        }

        if (frameCopy is not null)
        {
            fb.BlitScaledFill(frameCopy, vfX, vfY, vfW, vfH);
        }
        else
        {
            RenderHardwareStandbyViewfinder(fb, th, vfX, vfY, vfW, vfH);
        }

        // 2. Rule-of-Thirds Composition Grid
        if (_showGrid)
        {
            UInt32 gridCol = FramebufferCanvas.Rgba(255, 255, 255, 44);
            fb.FillRect(vfX + (vfW / 3), vfY, 1, vfH, gridCol);
            fb.FillRect(vfX + ((vfW * 2) / 3), vfY, 1, vfH, gridCol);
            fb.FillRect(vfX, vfY + (vfH / 3), vfW, 1, gridCol);
            fb.FillRect(vfX, vfY + ((vfH * 2) / 3), vfW, 1, gridCol);
        }

        // 3. Real LIS2HH12 2D Horizon Level Overlay
        if (_showLevel)
        {
            DrawHorizonLevel(fb, th, vfX + (vfW / 2), vfY + (vfH / 2), fb.Sc(54));
        }

        // 4. Live Telemetry Badge (Active camera lens + real FPS + ISO + Shutter)
        String sensorTag = _isFrontCamera ? "Front" : "Rear";
        String fpsTag = _liveFps >= 1.0f ? $" · {_liveFps:F0} fps" : String.Empty;
        String telem = $"{sensorTag}{fpsTag} · ISO {_reportedIso} · {FormatShutterShort(_reportedShutterSec)} · {LensName(_lensProfile)}";
        if (_burstMode) telem += " · 3×";
        Int32 telemPx = fb.Sc(10);
        Int32 telemW = Math.Min(vfW - fb.Sc(20), fb.MeasureText(telem, telemPx, 1) + fb.Sc(18));
        fb.FillRect(vfX + fb.Sc(10), vfY + fb.Sc(10), telemW, fb.Sc(22), FramebufferCanvas.Rgba(6, 9, 14, 178));
        fb.FillRect(vfX + fb.Sc(10), vfY + fb.Sc(10), fb.Sc(2), fb.Sc(22), th.Accent);
        fb.DrawText(vfX + fb.Sc(18), vfY + fb.Sc(25), telem, telemPx, 1, FramebufferCanvas.Hex(0xEEF3FA), telemW - fb.Sc(12));

        // 5. Live 32-Bin Luma Histogram Overlay (optional toggle)
        if (_showHistogram && histCopy.Length == 32)
        {
            Int32 hw = fb.Sc(108);
            Int32 hh = fb.Sc(42);
            Int32 hx = vfX + vfW - hw - fb.Sc(10);
            Int32 hy = vfY + fb.Sc(10);
            fb.FillRect(hx, hy, hw, hh, FramebufferCanvas.Rgba(6, 9, 14, 175));
            fb.StrokeRect(hx, hy, hw, hh, 1, FramebufferCanvas.Rgba(255, 255, 255, 50));
            Int32 maxBin = 1;
            for (Int32 i = 0; i < 32; i++)
            {
                if (histCopy[i] > maxBin) maxBin = histCopy[i];
            }

            Int32 bw = Math.Max(2, (hw - fb.Sc(8)) / 32);
            for (Int32 i = 0; i < 32; i++)
            {
                Int32 bh = Math.Max(1, (histCopy[i] * (hh - fb.Sc(8))) / maxBin);
                UInt32 barCol = i >= 29 ? th.Warn : (i <= 2 ? FramebufferCanvas.Rgba(150, 180, 230, 180) : FramebufferCanvas.Rgba(240, 244, 250, 210));
                fb.FillRect(hx + fb.Sc(4) + (i * bw), hy + hh - fb.Sc(4) - bh, Math.Max(1, bw - 1), bh, barCol);
            }
        }

        // 6. Tap-to-Focus / Spot-Meter Hitbox on Viewfinder (when no overlay open)
        if (_activeDial == DialNone && !_lensesOpen)
        {
            LiteUiPrimitives.AddHit(fb, hits, vfX, vfY, vfW, vfH, LiteAction.CameraTapFocus);
        }

        // Active Focus & Spot-Meter Reticle (Nokia L-Brackets)
        Int64 now = Environment.TickCount64;
        if (_focusExpireMs > now && _focusX >= vfX && _focusY >= vfY && _focusX <= vfX + vfW && _focusY <= vfY + vfH)
        {
            DrawLumiaFocusBrackets(fb, _focusX, _focusY, fb.Sc(30), _focusLocked ? th.Ok : FramebufferCanvas.Hex(0xF6D365));
        }

        // Timer Countdown Overlay
        if (_timerCountdown > 0)
        {
            String cd = _timerCountdown.ToString(CultureInfo.InvariantCulture);
            Int32 cw = fb.MeasureText(cd, fb.Sc(72), 2);
            fb.DrawText(vfX + ((vfW - cw) / 2), vfY + (vfH / 2) + fb.Sc(24), cd, fb.Sc(72), 2, FramebufferCanvas.Hex(0xFFFFFF), cw + 12);
        }

        // Shutter Flash Animation
        if (_shutterFlashExpireMs > now)
        {
            fb.FillRect(vfX, vfY, vfW, vfH, FramebufferCanvas.Rgba(255, 255, 255, 185));
        }

        // Transient Status Pill
        if (_statusBannerExpireMs > now && !String.IsNullOrEmpty(_statusBanner))
        {
            Int32 pw = Math.Min(vfW - fb.Sc(28), fb.Sc(340));
            Int32 px = vfX + ((vfW - pw) / 2);
            Int32 py = vfY + vfH - fb.Sc(44);
            fb.FillRect(px, py, pw, fb.Sc(32), FramebufferCanvas.Rgba(10, 12, 18, 224));
            fb.FillRect(px, py, fb.Sc(3), fb.Sc(32), th.Accent);
            fb.DrawText(px + fb.Sc(12), py + fb.Sc(21), _statusBanner, fb.Sc(11.5f), 1, FramebufferCanvas.Hex(0xFFFFFF), pw - fb.Sc(18));
        }

        // 7. Top Utility Strip (Flash | Timer | Grid | Level | Hist | Aspect | Close)
        RenderTopUtilityStrip(fb, hits, th, barH, topBarH);

        // 8. Nokia Pro Camera Strip + Shutter/Gallery/Flip/Lenses Deck (Portrait vs Landscape)
        if (land)
        {
            RenderLandscapeProControls(fb, hits, th, barH + topBarH, fb.Height - navH - (barH + topBarH), leftProW, rightDeckW);
        }
        else
        {
            RenderPortraitProControls(fb, hits, th, fb.Height - navH - botDeckH, botDeckH);
        }

        // 9. Interactive Concentric Nokia Pro Radial Arc Dial Overlay (when a Pro dial is selected!)
        if (_activeDial != DialNone)
        {
            RenderProConcentricDialOverlay(fb, hits, th, vfX, vfY, vfW, vfH);
        }
        else if (_lensesOpen)
        {
            RenderLumiaLensesDrawer(fb, hits, th, vfX, vfY, vfW, vfH);
        }
    }

    private void RenderTopUtilityStrip(FramebufferCanvas fb, List<HitBox> hits, LiteTheme th, Int32 barH, Int32 topBarH)
    {
        UInt32 white = FramebufferCanvas.Hex(0xFFFFFF);
        UInt32 dimBg = FramebufferCanvas.Hex(0x131720);
        fb.FillRect(0, barH, fb.Width, topBarH, FramebufferCanvas.Hex(0x080A0F));

        Int32 pad = fb.Sc(10);
        Int32 btnH = fb.Sc(32);
        Int32 topY = barH + ((topBarH - btnH) / 2);
        Int32 avail = fb.Width - (pad * 2);
        Int32 cols = 6;
        Int32 gap = fb.Sc(4);
        Int32 colW = (avail - (gap * (cols - 1))) / cols;

        String flashLbl = _flashMode switch { 1 => "Auto", 2 => "On", 3 => "Torch", _ => "Off" };
        String timerLbl = _timerSec > 0 ? $"{_timerSec}s" : "Off";
        String aspectLbl = _aspectMode switch { 1 => "16:9", 2 => "1:1", _ => "4:3" };

        Int32 x = pad;
        if (fb.IsLandscape)
        {
            LumuiChrome.DrawIconLabelButton(fb, hits, x, topY, colW, btnH, _flashMode > 0 ? th.Accent : dimBg, 0, white, LumuiDesignTokens.Glyphs.Bolt, 4, flashLbl, LiteAction.CameraCycleFlash);
            x += colW + gap;
            LumuiChrome.DrawIconLabelButton(fb, hits, x, topY, colW, btnH, _timerSec > 0 ? th.Accent : dimBg, 0, white, LumuiDesignTokens.Glyphs.Stopwatch, 3, timerLbl, LiteAction.CameraCycleTimer);
            x += colW + gap;
            LumuiChrome.DrawIconLabelButton(fb, hits, x, topY, colW, btnH, _showGrid ? th.Accent : dimBg, 0, white, LumuiDesignTokens.Glyphs.BorderAll, 3, "Grid", LiteAction.CameraToggleGrid);
            x += colW + gap;
            LumuiChrome.DrawIconLabelButton(fb, hits, x, topY, colW, btnH, _showLevel ? th.Accent : dimBg, 0, white, LumuiDesignTokens.Glyphs.Compass, 3, "Level", LiteAction.CameraToggleLevel);
            x += colW + gap;
            LumuiChrome.DrawIconLabelButton(fb, hits, x, topY, colW, btnH, _showHistogram ? th.Accent : dimBg, 0, white, LumuiDesignTokens.Glyphs.ChartLine, 3, "Hist", LiteAction.CameraToggleHistogram);
            x += colW + gap;
            LumuiChrome.DrawIconLabelButton(fb, hits, x, topY, colW, btnH, dimBg, 0, white, LumuiDesignTokens.Glyphs.Expand, 3, aspectLbl, LiteAction.CameraCycleAspect);
        }
        else
        {
            // Compact portrait utility strip: crisp icon+short-value for Flash/Timer/Aspect, pure icons for Grid/Level/Histogram
            Int32 iconW = fb.Sc(38);
            Int32 wideW = (avail - (iconW * 3) - (gap * 5)) / 3;
            DrawCompactTopPill(fb, hits, x, topY, wideW, btnH, _flashMode > 0 ? th.Accent : dimBg, white, LumuiDesignTokens.Glyphs.Bolt, 4, flashLbl, LiteAction.CameraCycleFlash);
            x += wideW + gap;
            DrawCompactTopPill(fb, hits, x, topY, wideW, btnH, _timerSec > 0 ? th.Accent : dimBg, white, LumuiDesignTokens.Glyphs.Stopwatch, 3, timerLbl, LiteAction.CameraCycleTimer);
            x += wideW + gap;
            LiteUiPrimitives.DrawIconButton(fb, hits, x, topY, iconW, btnH, _showGrid ? th.Accent : dimBg, 0, white, LumuiDesignTokens.Glyphs.BorderAll, fb.Sc(14), 3, LiteAction.CameraToggleGrid);
            x += iconW + gap;
            LiteUiPrimitives.DrawIconButton(fb, hits, x, topY, iconW, btnH, _showLevel ? th.Accent : dimBg, 0, white, LumuiDesignTokens.Glyphs.Compass, fb.Sc(14), 3, LiteAction.CameraToggleLevel);
            x += iconW + gap;
            LiteUiPrimitives.DrawIconButton(fb, hits, x, topY, iconW, btnH, _showHistogram ? th.Accent : dimBg, 0, white, LumuiDesignTokens.Glyphs.ChartLine, fb.Sc(14), 3, LiteAction.CameraToggleHistogram);
            x += iconW + gap;
            DrawCompactTopPill(fb, hits, x, topY, wideW, btnH, dimBg, white, LumuiDesignTokens.Glyphs.Expand, 3, aspectLbl, LiteAction.CameraCycleAspect);
        }
    }

    private void RenderPortraitProControls(FramebufferCanvas fb, List<HitBox> hits, LiteTheme th, Int32 deckY, Int32 deckH)
    {
        UInt32 white = FramebufferCanvas.Hex(0xFFFFFF);
        UInt32 dimBg = FramebufferCanvas.Hex(0x141822);
        fb.FillRect(0, deckY, fb.Width, deckH, FramebufferCanvas.Hex(0x090B11));
        fb.FillRect(0, deckY, fb.Width, 1, FramebufferCanvas.Rgba(255, 255, 255, 32));

        // Row 1: Nokia Pro Camera 5-Circle Manual Ring Bar (WB | ISO | S | EV | ZOOM)
        Int32 proRowY = deckY + fb.Sc(30);
        Int32 slotW = fb.Width / 5;
        DrawProDialCircle(fb, hits, th, (slotW * 0) + (slotW / 2), proRowY, DialWb, "WB", WbLabels[(Int32)_wbMode], _wbMode != CameraWhiteBalanceMode.Auto);
        DrawProDialCircle(fb, hits, th, (slotW * 1) + (slotW / 2), proRowY, DialIso, "ISO", IsoLabels[_isoStepIdx], _isoStepIdx > 0);
        DrawProDialCircle(fb, hits, th, (slotW * 2) + (slotW / 2), proRowY, DialShutter, "S", ShutterLabels[_shutterStepIdx], _shutterStepIdx > 0);
        DrawProDialCircle(fb, hits, th, (slotW * 3) + (slotW / 2), proRowY, DialEv, "EV", EvLabels[_evStep + 4], _evStep != 0);
        DrawProDialCircle(fb, hits, th, (slotW * 4) + (slotW / 2), proRowY, DialZoom, "ZOOM", ZoomLabels[_zoomStepIdx], _zoomStepIdx > 0);

        // Row 2: Mode switcher (LENSES | PHOTO | VIDEO | BURST)
        Int32 modeY = deckY + fb.Sc(64);
        Int32 midX = fb.Width / 2;

        // Left: Lenses pill (generous width so Natural / Vivid / Nordic Noir never clip!)
        String lensBtn = _burstMode ? "Burst 3×" : LensName(_lensProfile);
        DrawCompactTopPill(fb, hits, fb.Sc(12), modeY, fb.Sc(114), fb.Sc(28), _lensesOpen ? th.Accent : dimBg, white, LumuiDesignTokens.Glyphs.Sliders, 3, lensBtn, LiteAction.CameraToggleLenses);

        // Center: PHOTO / VIDEO tabs
        Int32 phW = fb.MeasureText("PHOTO", fb.Sc(11.5f), 1);
        Int32 vdW = fb.MeasureText("VIDEO", fb.Sc(11.5f), 1);
        fb.DrawText(midX - phW - fb.Sc(12), modeY + fb.Sc(18), "PHOTO", fb.Sc(11.5f), 1, !_isVideoMode ? white : FramebufferCanvas.Hex(0x7A8294), phW + 8);
        if (!_isVideoMode) fb.FillRect(midX - phW - fb.Sc(12), modeY + fb.Sc(24), phW, fb.Sc(2), th.Accent);
        LiteUiPrimitives.AddHit(fb, hits, midX - phW - fb.Sc(22), modeY, phW + fb.Sc(20), fb.Sc(30), LiteAction.CameraSetMode, 0);

        fb.DrawText(midX + fb.Sc(12), modeY + fb.Sc(18), "VIDEO", fb.Sc(11.5f), 1, _isVideoMode ? white : FramebufferCanvas.Hex(0x7A8294), vdW + 8);
        if (_isVideoMode) fb.FillRect(midX + fb.Sc(12), modeY + fb.Sc(24), vdW, fb.Sc(2), th.Accent);
        LiteUiPrimitives.AddHit(fb, hits, midX + fb.Sc(4), modeY, vdW + fb.Sc(20), fb.Sc(30), LiteAction.CameraSetMode, 1);

        // Right: Reset Auto pill (visible when any Pro dial is manual)
        Boolean anyManual = _wbMode != CameraWhiteBalanceMode.Auto || _isoStepIdx > 0 || _shutterStepIdx > 0 || _evStep != 0 || _zoomStepIdx > 0;
        if (anyManual)
        {
            LiteUiPrimitives.DrawButton(fb, hits, fb.Width - fb.Sc(88), modeY, fb.Sc(74), fb.Sc(28), dimBg, th.Accent, white, "AUTO", fb.Sc(10.5f), 1, LiteAction.CameraResetProAuto);
        }

        // Row 3: Gallery Thumbnail | Camera Shutter Ring | Front-Rear Lens Flip
        Int32 rowCy = deckY + fb.Sc(138);
        DrawThumbShutterFlip(fb, hits, th, fb.Sc(46), midX, fb.Width - fb.Sc(48), rowCy, horizontal: true);
    }

    private void RenderLandscapeProControls(FramebufferCanvas fb, List<HitBox> hits, LiteTheme th, Int32 topY, Int32 bodyH, Int32 leftW, Int32 rightW)
    {
        UInt32 white = FramebufferCanvas.Hex(0xFFFFFF);
        UInt32 dimBg = FramebufferCanvas.Hex(0x141822);

        // Left Column: Vertical Pro Camera 5-dial column (WB, ISO, S, EV, ZOOM)
        fb.FillRect(0, topY, leftW, bodyH, FramebufferCanvas.Hex(0x080A10));
        fb.FillRect(leftW - 1, topY, 1, bodyH, FramebufferCanvas.Rgba(255, 255, 255, 28));
        Int32 slotH = bodyH / 5;
        Int32 lcx = leftW / 2;
        DrawProDialCircle(fb, hits, th, lcx, topY + (slotH * 0) + (slotH / 2), DialWb, "WB", WbLabels[(Int32)_wbMode], _wbMode != CameraWhiteBalanceMode.Auto);
        DrawProDialCircle(fb, hits, th, lcx, topY + (slotH * 1) + (slotH / 2), DialIso, "ISO", IsoLabels[_isoStepIdx], _isoStepIdx > 0);
        DrawProDialCircle(fb, hits, th, lcx, topY + (slotH * 2) + (slotH / 2), DialShutter, "S", ShutterLabels[_shutterStepIdx], _shutterStepIdx > 0);
        DrawProDialCircle(fb, hits, th, lcx, topY + (slotH * 3) + (slotH / 2), DialEv, "EV", EvLabels[_evStep + 4], _evStep != 0);
        DrawProDialCircle(fb, hits, th, lcx, topY + (slotH * 4) + (slotH / 2), DialZoom, "ZOOM", ZoomLabels[_zoomStepIdx], _zoomStepIdx > 0);

        // Right Column: Lenses button + Gallery + Shutter + Flip (vertical landscape grip!)
        Int32 rx = fb.Width - rightW;
        Int32 rcx = rx + (rightW / 2);
        fb.FillRect(rx, topY, rightW, bodyH, FramebufferCanvas.Hex(0x080A10));
        fb.FillRect(rx, topY, 1, bodyH, FramebufferCanvas.Rgba(255, 255, 255, 28));

        // Top of right column: Lenses pill
        LumuiChrome.DrawIconLabelButton(fb, hits, rx + fb.Sc(8), topY + fb.Sc(10), rightW - fb.Sc(16), fb.Sc(30), _lensesOpen ? th.Accent : dimBg, 0, white, LumuiDesignTokens.Glyphs.Sliders, 3, "Lenses", LiteAction.CameraToggleLenses);

        // Vertical stack: Flip (upper), Shutter (center), Gallery (lower)
        Int32 flipCy = topY + fb.Sc(84);
        Int32 shutCy = topY + (bodyH / 2) + fb.Sc(8);
        Int32 thumbCy = topY + bodyH - fb.Sc(46);
        DrawThumbShutterFlip(fb, hits, th, thumbCy, shutCy, flipCy, rcx, horizontal: false);
    }

    private static void DrawCompactTopPill(
        FramebufferCanvas fb,
        List<HitBox> hits,
        Int32 x, Int32 y, Int32 w, Int32 h,
        UInt32 bg, UInt32 fg,
        Int32 glyph, Int32 glyphStyle,
        String label,
        LiteAction action)
    {
        fb.FillRect(x, y, w, h, bg);
        Int32 px = fb.Sc(10.5f);
        Int32 gPx = fb.Sc(12);
        Int32 lw = fb.MeasureText(label, px, 1);
        Int32 totalW = gPx + fb.Sc(5) + lw;
        Int32 sx = x + Math.Max(fb.Sc(5), (w - totalW) / 2);
        Int32 cy = y + (h / 2);
        fb.DrawGlyphCentered(sx + (gPx / 2), cy, glyph, gPx, glyphStyle, fg);
        fb.DrawText(sx + gPx + fb.Sc(5), cy + ((px * 7) / 20), label, px, 1, fg, Math.Max(8, (x + w) - (sx + gPx + fb.Sc(8))));
        LiteUiPrimitives.AddHit(fb, hits, x, y, w, h, action);
    }

    private void DrawProDialCircle(
        FramebufferCanvas fb,
        List<HitBox> hits,
        LiteTheme th,
        Int32 cx,
        Int32 cy,
        Int32 dialId,
        String tag,
        String value,
        Boolean isManual)
    {
        Boolean selected = _activeDial == dialId;
        Int32 rad = fb.Sc(22);
        UInt32 bg = selected ? th.Accent : FramebufferCanvas.Hex(0x141822);
        UInt32 ring = selected
            ? FramebufferCanvas.Hex(0xFFFFFF)
            : (isManual ? th.Accent : FramebufferCanvas.Rgba(255, 255, 255, 95));
        UInt32 fg = FramebufferCanvas.Hex(0xFFFFFF);

        fb.FillCircle(cx, cy, rad, bg);
        fb.CircleOutline(cx, cy, rad, fb.Sc(isManual || selected ? 2.0f : 1.3f), ring);

        Int32 tagPx = fb.Sc(8.5f);
        Int32 tw = fb.MeasureText(tag, tagPx, 1);
        fb.DrawText(cx - (tw / 2), cy - fb.Sc(2), tag, tagPx, 1, selected ? fg : FramebufferCanvas.Hex(0xAAB4C6), rad * 2);

        Int32 valPx = fb.Sc(9.5f);
        Int32 vw = fb.MeasureText(value, valPx, 1);
        fb.DrawText(cx - (vw / 2), cy + fb.Sc(11), value, valPx, 1, fg, rad * 2);

        LiteUiPrimitives.AddHit(fb, hits, cx - rad - fb.Sc(6), cy - rad - fb.Sc(6), (rad * 2) + fb.Sc(12), (rad * 2) + fb.Sc(12), LiteAction.CameraSelectProDial, dialId);
    }

    private void DrawThumbShutterFlip(
        FramebufferCanvas fb,
        List<HitBox> hits,
        LiteTheme th,
        Int32 thumbCoord,
        Int32 shutCoord,
        Int32 flipCoord,
        Int32 fixedCoord,
        Boolean horizontal)
    {
        UInt32 white = FramebufferCanvas.Hex(0xFFFFFF);
        UInt32 dimBg = FramebufferCanvas.Hex(0x141822);

        Int32 thumbCx = horizontal ? thumbCoord : fixedCoord;
        Int32 thumbCy = horizontal ? fixedCoord : thumbCoord;
        Int32 shutCx = horizontal ? shutCoord : fixedCoord;
        Int32 shutCy = horizontal ? fixedCoord : shutCoord;
        Int32 flipCx = horizontal ? flipCoord : fixedCoord;
        Int32 flipCy = horizontal ? fixedCoord : flipCoord;

        // Gallery Thumbnail
        Int32 thSz = fb.Sc(46);
        Int32 thX = thumbCx - (thSz / 2);
        Int32 thY = thumbCy - (thSz / 2);
        if (_lastCaptureThumb is not null)
        {
            fb.BlitOpaqueClipped(_lastCaptureThumb, thX, thY, thSz, thSz);
        }
        else
        {
            fb.FillRect(thX, thY, thSz, thSz, dimBg);
            fb.DrawGlyphCentered(thumbCx, thumbCy, 0xF03E, fb.Sc(16), 3, white);
        }

        fb.StrokeRect(thX, thY, thSz, thSz, fb.Sc(1.5f), FramebufferCanvas.Rgba(255, 255, 255, 145));
        LiteUiPrimitives.AddHit(fb, hits, thX - fb.Sc(6), thY - fb.Sc(6), thSz + fb.Sc(12), thSz + fb.Sc(12), LiteAction.CameraOpenGallery);

        // Large Camera Shutter Button
        Int32 outerR = fb.Sc(34);
        Int32 innerR = fb.Sc(26);
        fb.CircleOutline(shutCx, shutCy, outerR, fb.Sc(3.0f), white);
        if (_isVideoMode)
        {
            if (_isRecording)
            {
                Int32 sq = fb.Sc(22);
                fb.FillRect(shutCx - (sq / 2), shutCy - (sq / 2), sq, sq, th.Danger);
            }
            else
            {
                fb.FillCircle(shutCx, shutCy, innerR - fb.Sc(4), th.Danger);
            }
        }
        else
        {
            fb.FillCircle(shutCx, shutCy, innerR, _burstMode ? th.Accent : white);
            if (_burstMode)
            {
                String bLbl = "3×";
                Int32 bw = fb.MeasureText(bLbl, fb.Sc(14), 1);
                fb.DrawText(shutCx - (bw / 2), shutCy + fb.Sc(5), bLbl, fb.Sc(14), 1, white, bw + 6);
            }
        }

        LiteUiPrimitives.AddHit(fb, hits, shutCx - outerR - fb.Sc(6), shutCy - outerR - fb.Sc(6), (outerR * 2) + fb.Sc(12), (outerR * 2) + fb.Sc(12), LiteAction.CameraShutter);

        // Front / Rear Camera Flip Circle
        Int32 flipR = fb.Sc(23);
        fb.FillCircle(flipCx, flipCy, flipR, dimBg);
        fb.CircleOutline(flipCx, flipCy, flipR, fb.Sc(1.5f), FramebufferCanvas.Rgba(255, 255, 255, 125));
        fb.DrawGlyphCentered(flipCx, flipCy, 0xF021, fb.Sc(16), 3, white);
        String lensLbl = _isFrontCamera ? "Front" : "Rear";
        Int32 lw = fb.MeasureText(lensLbl, fb.Sc(9.5f), 1);
        fb.DrawText(flipCx - (lw / 2), flipCy + flipR + fb.Sc(12), lensLbl, fb.Sc(9.5f), 1, FramebufferCanvas.Hex(0xB8C2D2), lw + 8);
        LiteUiPrimitives.AddHit(fb, hits, flipCx - flipR - fb.Sc(8), flipCy - flipR - fb.Sc(8), (flipR * 2) + fb.Sc(16), (flipR * 2) + fb.Sc(22), LiteAction.CameraFlip);
    }

    /// <summary>
    /// Iconic Nokia Lumia Pro Camera Concentric Radial Arc Overlay!
    /// Draws a smooth curved arc with clickable tactile value ticks along the arc.
    /// </summary>
    private void RenderProConcentricDialOverlay(FramebufferCanvas fb, List<HitBox> hits, LiteTheme th, Int32 vfX, Int32 vfY, Int32 vfW, Int32 vfH)
    {
        (String title, String[] labels, Int32 currentIdx) = _activeDial switch
        {
            DialWb => ("WHITE BALANCE", WbLabels, (Int32)_wbMode),
            DialIso => ("ISO SENSITIVITY", IsoLabels, _isoStepIdx),
            DialShutter => ("SHUTTER SPEED", ShutterLabels, _shutterStepIdx),
            DialEv => ("EXPOSURE COMP", EvLabels, _evStep + 4),
            DialZoom => ("ZOOM", ZoomLabels, _zoomStepIdx),
            _ => (String.Empty, [], 0)
        };
        if (labels.Length == 0) return;

        // Subtle vignette backdrop over lower/side region of viewfinder
        Int32 panelH = Math.Min(vfH - fb.Sc(20), fb.Sc(230));
        Int32 panelY = vfY + vfH - panelH;
        fb.FillVGradAlpha(vfX, panelY, vfW, panelH, FramebufferCanvas.Rgba(6, 9, 15, 20), FramebufferCanvas.Rgba(6, 9, 15, 232));

        // Concentric Nokia Pro Arc centered below the viewfinder bottom edge
        Int32 cx = vfX + (vfW / 2);
        Int32 rad = Math.Clamp((Int32)(Math.Min(vfW, vfH) * 0.44f), fb.Sc(118), fb.Sc(185));
        Int32 cy = vfY + vfH + (rad / 2) - fb.Sc(18);
        Single startDeg = 202.0f;
        Single endDeg = 338.0f;

        fb.DrawArc(cx, cy, rad, fb.Sc(38), startDeg - 4.0f, endDeg + 4.0f, FramebufferCanvas.Rgba(12, 16, 24, 210));
        fb.DrawArc(cx, cy, rad, fb.Sc(2.2f), startDeg, endDeg, FramebufferCanvas.Rgba(255, 255, 255, 85));

        Single activeFrac = labels.Length > 1 ? (Single)currentIdx / (labels.Length - 1) : 0.0f;
        Single activeDeg = startDeg + (activeFrac * (endDeg - startDeg));
        if (activeDeg > startDeg + 1.0f)
        {
            fb.DrawArc(cx, cy, rad, fb.Sc(3.5f), startDeg, activeDeg, th.Accent);
        }

        // Title + live active value centered above arc
        String headline = $"{title}  ·  {labels[Math.Clamp(currentIdx, 0, labels.Length - 1)]}";
        Int32 hw = fb.MeasureText(headline, fb.Sc(12), 1);
        fb.DrawText(cx - (hw / 2), cy - rad - fb.Sc(34), headline, fb.Sc(12), 1, FramebufferCanvas.Hex(0xFFFFFF), vfW - fb.Sc(24));

        // Value nodes placed cleanly along the arc
        Int32 n = labels.Length;
        for (Int32 i = 0; i < n; i++)
        {
            Single frac = n > 1 ? (Single)i / (n - 1) : 0.5f;
            Single deg = startDeg + (frac * (endDeg - startDeg));
            Single radAng = deg * (MathF.PI / 180.0f);
            Int32 nx = cx + (Int32)MathF.Round(MathF.Cos(radAng) * rad);
            Int32 ny = cy + (Int32)MathF.Round(MathF.Sin(radAng) * rad);
            Boolean sel = i == currentIdx;

            Int32 pillR = sel ? fb.Sc(22) : fb.Sc(17);
            fb.FillCircle(nx, ny, pillR, sel ? th.Accent : FramebufferCanvas.Hex(0x1B212E));
            fb.CircleOutline(nx, ny, pillR, fb.Sc(sel ? 2.0f : 1.0f), sel ? FramebufferCanvas.Hex(0xFFFFFF) : FramebufferCanvas.Rgba(255, 255, 255, 95));

            Int32 px = fb.Sc(sel ? 10.5f : 9.0f);
            Int32 lw = fb.MeasureText(labels[i], px, 1);
            fb.DrawText(nx - (lw / 2), ny + fb.Sc(4), labels[i], px, 1, FramebufferCanvas.Hex(0xFFFFFF), pillR * 2);

            LiteUiPrimitives.AddHit(fb, hits, nx - pillR - fb.Sc(6), ny - pillR - fb.Sc(6), (pillR * 2) + fb.Sc(12), (pillR * 2) + fb.Sc(12), LiteAction.CameraSetProValue, i);
        }

        // Done / Dismiss pill centered inside arc
        Int32 doneW = fb.Sc(110);
        Int32 doneH = fb.Sc(30);
        Int32 doneY = Math.Min(vfY + vfH - doneH - fb.Sc(10), cy - rad + fb.Sc(42));
        LiteUiPrimitives.DrawButton(fb, hits, cx - (doneW / 2), doneY, doneW, doneH, FramebufferCanvas.Hex(0x151A26), FramebufferCanvas.Rgba(255, 255, 255, 110), FramebufferCanvas.Hex(0xFFFFFF), "Done", fb.Sc(11.5f), 1, LiteAction.CameraSelectProDial, DialNone);
    }

    private void RenderLumiaLensesDrawer(FramebufferCanvas fb, List<HitBox> hits, LiteTheme th, Int32 vfX, Int32 vfY, Int32 vfW, Int32 vfH)
    {
        Int32 pad = fb.Sc(14);
        Int32 cols = fb.IsLandscape ? 3 : 2;
        Int32 cardH = fb.Sc(58);
        Int32 gap = fb.Sc(8);
        Int32 rows = (6 + cols - 1) / cols;
        Int32 drawerH = fb.Sc(46) + (rows * cardH) + ((rows - 1) * gap) + pad;
        Int32 drawerY = Math.Max(vfY, vfY + vfH - drawerH);

        fb.FillRect(vfX, drawerY, vfW, drawerH, FramebufferCanvas.Rgba(8, 11, 17, 238));
        fb.FillRect(vfX, drawerY, vfW, fb.Sc(2), th.Accent);

        fb.DrawText(vfX + pad, drawerY + fb.Sc(28), "LENSES", fb.Sc(13), 1, FramebufferCanvas.Hex(0xFFFFFF), vfW - fb.Sc(96));
        LiteUiPrimitives.DrawButton(fb, hits, vfX + vfW - pad - fb.Sc(68), drawerY + fb.Sc(8), fb.Sc(68), fb.Sc(28), FramebufferCanvas.Hex(0x191F2B), 0, FramebufferCanvas.Hex(0xFFFFFF), "Close", fb.Sc(11), 1, LiteAction.CameraToggleLenses);

        Int32 colW = (vfW - (pad * 2) - ((cols - 1) * gap)) / cols;
        CameraLensProfile[] profiles =
        [
            CameraLensProfile.Natural,
            CameraLensProfile.Vivid,
            CameraLensProfile.NordicNoir,
            CameraLensProfile.WarmFilm,
            CameraLensProfile.HdrBoost
        ];

        for (Int32 i = 0; i < 6; i++)
        {
            Int32 r = i / cols;
            Int32 c = i % cols;
            Int32 cx = vfX + pad + (c * (colW + gap));
            Int32 cy = drawerY + fb.Sc(44) + (r * (cardH + gap));

            if (i < 5)
            {
                CameraLensProfile prof = profiles[i];
                Boolean active = !_burstMode && _lensProfile == prof;
                fb.FillRect(cx, cy, colW, cardH, active ? th.Accent : FramebufferCanvas.Hex(0x161B26));
                fb.StrokeRect(cx, cy, colW, cardH, fb.Sc(1.2f), active ? FramebufferCanvas.Hex(0xFFFFFF) : FramebufferCanvas.Rgba(255, 255, 255, 42));
                fb.DrawText(cx + fb.Sc(10), cy + fb.Sc(24), LensName(prof), fb.Sc(13), 1, FramebufferCanvas.Hex(0xFFFFFF), colW - fb.Sc(18));
                fb.DrawText(cx + fb.Sc(10), cy + fb.Sc(43), LensTagline(prof), fb.Sc(9.5f), 0, active ? FramebufferCanvas.Hex(0xF0F4FA) : FramebufferCanvas.Hex(0x9BA4B5), colW - fb.Sc(18));
                LiteUiPrimitives.AddHit(fb, hits, cx, cy, colW, cardH, LiteAction.CameraSelectLens, (Int32)prof);
            }
            else
            {
                Boolean active = _burstMode;
                fb.FillRect(cx, cy, colW, cardH, active ? th.Accent : FramebufferCanvas.Hex(0x161B26));
                fb.StrokeRect(cx, cy, colW, cardH, fb.Sc(1.2f), active ? FramebufferCanvas.Hex(0xFFFFFF) : FramebufferCanvas.Rgba(255, 255, 255, 42));
                fb.DrawText(cx + fb.Sc(10), cy + fb.Sc(24), "Smart Burst 3×", fb.Sc(13), 1, FramebufferCanvas.Hex(0xFFFFFF), colW - fb.Sc(18));
                fb.DrawText(cx + fb.Sc(10), cy + fb.Sc(43), "3 rapid full-res shots", fb.Sc(9.5f), 0, active ? FramebufferCanvas.Hex(0xF0F4FA) : FramebufferCanvas.Hex(0x9BA4B5), colW - fb.Sc(18));
                LiteUiPrimitives.AddHit(fb, hits, cx, cy, colW, cardH, LiteAction.CameraBurst);
            }
        }
    }

    private void DrawHorizonLevel(FramebufferCanvas fb, LiteTheme th, Int32 cx, Int32 cy, Int32 halfLen)
    {
        Boolean isLevel = MathF.Abs(_horizonDeg) <= 1.8f;
        UInt32 refCol = FramebufferCanvas.Rgba(255, 255, 255, 70);
        UInt32 barCol = isLevel ? th.Ok : FramebufferCanvas.Rgba(255, 255, 255, 195);

        // Fixed outer reference ticks
        fb.FillRect(cx - halfLen - fb.Sc(12), cy - 1, fb.Sc(8), 2, refCol);
        fb.FillRect(cx + halfLen + fb.Sc(4), cy - 1, fb.Sc(8), 2, refCol);

        // Live tilted bar driven by LIS2HH12 accelerometer
        Single rad = _horizonDeg * (MathF.PI / 180.0f);
        Single dx = MathF.Cos(rad) * halfLen;
        Single dy = MathF.Sin(rad) * halfLen;
        fb.DrawThickLine(cx - dx, cy - dy, cx + dx, cy + dy, fb.Sc(isLevel ? 2.2f : 1.6f), barCol);
        fb.FillCircle(cx, cy, fb.Sc(2), barCol);
    }

    private static void DrawLumiaFocusBrackets(FramebufferCanvas fb, Int32 cx, Int32 cy, Int32 r, UInt32 col)
    {
        Int32 arm = Math.Max(8, r / 2);
        Int32 thk = Math.Max(2, fb.Sc(2));
        Int32 x0 = cx - r;
        Int32 y0 = cy - r;
        Int32 x1 = cx + r;
        Int32 y1 = cy + r;

        // Top-left
        fb.FillRect(x0, y0, arm, thk, col);
        fb.FillRect(x0, y0, thk, arm, col);
        // Top-right
        fb.FillRect(x1 - arm, y0, arm, thk, col);
        fb.FillRect(x1 - thk, y0, thk, arm, col);
        // Bottom-left
        fb.FillRect(x0, y1 - thk, arm, thk, col);
        fb.FillRect(x0, y1 - arm, thk, arm, col);
        // Bottom-right
        fb.FillRect(x1 - arm, y1 - thk, arm, thk, col);
        fb.FillRect(x1 - thk, y1 - arm, thk, arm, col);
        // Center spot dot
        fb.FillCircle(cx, cy, Math.Max(2, fb.Sc(2)), col);
    }

    private void RenderHardwareStandbyViewfinder(FramebufferCanvas fb, LiteTheme th, Int32 x, Int32 y, Int32 w, Int32 h)
    {
        fb.FillVGradAlpha(x, y, w, h, FramebufferCanvas.Hex(0x131722), FramebufferCanvas.Hex(0x0B0E14));

        Int32 pad = fb.Sc(22);
        String lensTitle = _isFrontCamera ? "Front camera" : "Rear camera";
        String busInfo = _cciBusReady ? "Camera ready" : "Camera standby";

        Int32 cx = x + (w / 2);
        Int32 cy = y + (h / 2) - fb.Sc(16);
        fb.CircleOutline(cx, cy, fb.Sc(44), fb.Sc(1.5f), FramebufferCanvas.Rgba(255, 255, 255, 70));
        fb.CircleOutline(cx, cy, fb.Sc(30), fb.Sc(1.4f), th.Accent);
        fb.DrawGlyphCentered(cx, cy, 0xF030, fb.Sc(20), 3, FramebufferCanvas.Hex(0xDCE4F0));

        Int32 tw = fb.MeasureText(lensTitle, fb.Sc(17), 2);
        fb.DrawText(cx - (tw / 2), cy + fb.Sc(68), lensTitle, fb.Sc(17), 2, FramebufferCanvas.Hex(0xFFFFFF), w - (pad * 2));

        String sub = LumuiLocale.T(String.IsNullOrEmpty(_streamDiag) ? "Starting camera..." : _streamDiag);
        Int32 sw = fb.MeasureText(sub, fb.Sc(11), 0);
        fb.DrawText(Math.Max(x + pad, cx - (sw / 2)), cy + fb.Sc(92), sub, fb.Sc(11), 0, FramebufferCanvas.Hex(0x9BA3B2), w - (pad * 2));

        fb.DrawText(x + pad, y + fb.Sc(46), busInfo, fb.Sc(10), 1, FramebufferCanvas.Hex(0x9BA3B2), w - (pad * 2));
        fb.DrawText(x + pad, y + fb.Sc(64), $"ISO {_reportedIso}  •  {FormatShutterShort(_reportedShutterSec)}  •  {_ambientLux} lux  •  EV {_evStep * 0.5:F1}", fb.Sc(11), 1, FramebufferCanvas.Hex(0xDCE4F0), w - (pad * 2));
    }

    public Boolean HandleAction(HitBox hit, Int32 tapX, Int32 tapY)
    {
        switch (hit.Action)
        {
            case LiteAction.CameraShutter:
                _activeDial = DialNone;
                _lensesOpen = false;
                TriggerShutter();
                return true;
            case LiteAction.CameraFlip:
                _activeDial = DialNone;
                _lensesOpen = false;
                _isFrontCamera = !_isFrontCamera;
                _isRecording = false;
                StartActiveCameraStream();
                ShowBanner(_isFrontCamera ? "Front camera" : "Rear camera");
                return true;
            case LiteAction.CameraSetMode:
                _isVideoMode = hit.Param == 1;
                _isRecording = false;
                return true;
            case LiteAction.CameraCycleFlash:
                _flashMode = (_flashMode + 1) % 4;
                ApplyTorchHardware(_flashMode == 3);
                return true;
            case LiteAction.CameraCycleTimer:
                _timerSec = _timerSec switch { 0 => 3, 3 => 10, _ => 0 };
                _timerCountdown = 0;
                return true;
            case LiteAction.CameraToggleGrid:
                _showGrid = !_showGrid;
                return true;
            case LiteAction.CameraToggleLevel:
                _showLevel = !_showLevel;
                return true;
            case LiteAction.CameraToggleHistogram:
                _showHistogram = !_showHistogram;
                return true;
            case LiteAction.CameraCycleAspect:
                _aspectMode = (_aspectMode + 1) % 3;
                return true;
            case LiteAction.CameraCycleEv:
                _evStep = _evStep >= 4 ? -4 : (_evStep + 1);
                _manualDirty = true;
                return true;
            case LiteAction.CameraSelectProDial:
                _lensesOpen = false;
                _activeDial = (_activeDial == hit.Param || hit.Param == DialNone) ? DialNone : hit.Param;
                return true;
            case LiteAction.CameraSetProValue:
                ApplyDialValueSelection(hit.Param);
                return true;
            case LiteAction.CameraResetProAuto:
                _wbMode = CameraWhiteBalanceMode.Auto;
                _isoStepIdx = 0;
                _shutterStepIdx = 0;
                _evStep = 0;
                _zoomStepIdx = 0;
                _activeDial = DialNone;
                _manualDirty = true;
                ShowBanner("Pro Camera reset to Auto");
                return true;
            case LiteAction.CameraToggleLenses:
                _activeDial = DialNone;
                _lensesOpen = !_lensesOpen;
                return true;
            case LiteAction.CameraSelectLens:
                _burstMode = false;
                _lensProfile = (CameraLensProfile)Math.Clamp(hit.Param, 0, 4);
                _lensesOpen = false;
                ShowBanner($"Lens: {LensName(_lensProfile)}");
                return true;
            case LiteAction.CameraBurst:
                _burstMode = !_burstMode;
                _lensesOpen = false;
                ShowBanner(_burstMode ? "Smart Burst 3× enabled" : "Single shot mode");
                return true;
            case LiteAction.CameraTapFocus:
                _focusX = tapX;
                _focusY = tapY;
                _spotNormX = Math.Clamp((Single)(tapX - hit.X) / Math.Max(1, hit.W), 0.1f, 0.9f);
                _spotNormY = Math.Clamp((Single)(tapY - hit.Y) / Math.Max(1, hit.H), 0.1f, 0.9f);
                _focusLocked = true;
                _focusExpireMs = Environment.TickCount64 + 1800;
                return true;
            case LiteAction.CameraOpenGallery:
                _rt.System.RequestLaunchApp("photos");
                return true;
            default:
                return false;
        }
    }

    private void ApplyDialValueSelection(Int32 idx)
    {
        switch (_activeDial)
        {
            case DialWb:
                _wbMode = (CameraWhiteBalanceMode)Math.Clamp(idx, 0, WbLabels.Length - 1);
                ShowBanner($"White Balance: {WbLabels[(Int32)_wbMode]}");
                break;
            case DialIso:
                _isoStepIdx = Math.Clamp(idx, 0, IsoSteps.Length - 1);
                _manualDirty = true;
                ShowBanner(_isoStepIdx == 0 ? "ISO: Auto" : $"ISO {IsoSteps[_isoStepIdx]}");
                break;
            case DialShutter:
                _shutterStepIdx = Math.Clamp(idx, 0, ShutterSecSteps.Length - 1);
                _manualDirty = true;
                ShowBanner(_shutterStepIdx == 0 ? "Shutter: Auto" : $"Shutter: {ShutterLabels[_shutterStepIdx]}");
                break;
            case DialEv:
                _evStep = EvSteps[Math.Clamp(idx, 0, EvSteps.Length - 1)];
                _manualDirty = true;
                ShowBanner($"Exposure: {EvLabels[_evStep + 4]} EV");
                break;
            case DialZoom:
                _zoomStepIdx = Math.Clamp(idx, 0, ZoomSteps.Length - 1);
                ShowBanner($"Zoom: {ZoomLabels[_zoomStepIdx]}");
                break;
        }
    }

    public void Dispose()
    {
        ApplyTorchHardware(false);
        StopActiveCameraStream();
    }
}
