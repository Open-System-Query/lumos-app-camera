using LUMOS.Sdk;
using LUMOS.UI;
using LUMOS.Core;

namespace LUMOS.App.Camera;

public static class AppModule
{
    public static readonly LumosAppManifest Manifest = new(
        Id: "camera",
        DisplayName: "Camera",
        Version: "1.0.0",
        Category: "Media",
        BrandHex: "#242A36",
        IconGlyph: LumuiDesignTokens.Glyphs.Camera,
        RequiredPermissions: [LumosPermission.HardwareCamera, LumosPermission.StorageMedia]);

    public static void Register() =>
        LumosAppRegistry.Register(Manifest, static (ctx, subArg) => new CameraLumosApp(ctx));

    private sealed class CameraLumosApp(ILumosAppContext ctx) : ILumosApp
    {
        private readonly LumosCameraApp _inner = new LumosCameraApp(ctx);

        public String AppId => Manifest.Id;
        public LumosAppManifest Manifest => AppModule.Manifest;
        public Boolean IsCapturingDrag => false;
        public Boolean PreferDarkStatusBar => true;
        public Boolean NeedsPeriodicTick => _inner.NeedsPeriodicTick;
        public Boolean ConsumeAsyncDirty() => _inner.ConsumeNewFrame();
        public void Render(FramebufferCanvas fb, List<HitBox> hits, LiteTheme th, Int32 barH, Int32 navH) => _inner.Render(fb, hits, th, barH, navH);
        public Boolean HandleAction(HitBox hit, Int32 tapX = 0, Int32 tapY = 0) => _inner.HandleAction(hit, tapX, tapY);
        public Boolean OnHardwareBack() => false;
        public void OnVerticalScroll(Int32 deltaY) {  }
        public void OnHorizontalScroll(Int32 deltaX) {  }
        public Boolean TryBeginPointerDown(Int32 x, Int32 y) => false;
        public Boolean TryDragMove(Int32 x, Int32 y, Int32 dx, Int32 dy) => false;
        public Boolean TryDragEnd(Int32 x, Int32 y) => false;
        public Boolean TryHandleLongPress(Int32 x, Int32 y) => false;
        public void OnHardwareCameraFocus() { _inner.TriggerHardwareFocus(); }
        public void OnHardwareCameraShutter() { _inner.TriggerShutter(); }
        public String? DumpDiagnosticSummary() => null;
        public void Tick() { _inner.Tick(); }
        public void Dispose() { _inner.Dispose(); }
    }
}
