using System.Diagnostics;
using System.Windows;
using System.Windows.Media;
using System.Windows.Media.Imaging;

namespace AirPodsCalibration;

public sealed class HeadPreview : FrameworkElement
{
    private static readonly Lazy<HeadModel> Model = new(() =>
        HeadModel.Load(Application.GetResourceStream(
            new Uri("pack://application:,,,/AirPodsCalibration;component/Assets/calibration-head.obj"))
            .Stream));

    private readonly Stopwatch animation = new();
    private HeadRasterizer? rasterizer;
    private WriteableBitmap? bitmap;
    private uint[] pixels = [];
    private (float Yaw, float Pitch) from, current;
    private int step = -1;
    private Color lastInk;
    private bool dirty = true;

    public static readonly DependencyProperty InkProperty = DependencyProperty.Register(
        nameof(Ink), typeof(Brush), typeof(HeadPreview),
        new FrameworkPropertyMetadata(Brushes.White, FrameworkPropertyMetadataOptions.AffectsRender,
            (element, _) => ((HeadPreview)element).dirty = true));

    public Brush Ink
    {
        get => (Brush)GetValue(InkProperty);
        set => SetValue(InkProperty, value);
    }

    public HeadPreview()
    {
        Loaded += (_, _) => CompositionTarget.Rendering += RenderFrame;
        Unloaded += (_, _) => CompositionTarget.Rendering -= RenderFrame;
    }

    internal void ShowStep(int nextStep)
    {
        if (nextStep == step) return;
        from = current;
        step = nextStep;
        animation.Restart();
        InvalidateVisual();
    }

    private void RenderFrame(object? sender, EventArgs args)
    {
        var next = DemoPose();
        if (MathF.Abs(next.Yaw - current.Yaw) < .025f && MathF.Abs(next.Pitch - current.Pitch) < .025f)
            return;
        current = next;
        dirty = true;
        InvalidateVisual();
    }

    protected override void OnRender(DrawingContext context)
    {
        base.OnRender(context);
        if (ActualWidth < 1 || ActualHeight < 1) return;
        var dpi = VisualTreeHelper.GetDpi(this);
        var width = Math.Clamp((int)Math.Ceiling(ActualWidth * dpi.DpiScaleX), 1, 560);
        var height = Math.Clamp((int)Math.Ceiling(ActualHeight * dpi.DpiScaleY), 1, 640);
        if (bitmap is null || bitmap.PixelWidth != width || bitmap.PixelHeight != height)
        {
            bitmap = new WriteableBitmap(width, height, dpi.PixelsPerInchX, dpi.PixelsPerInchY,
                PixelFormats.Pbgra32, null);
            pixels = new uint[width * height];
            dirty = true;
        }
        var ink = (Ink as SolidColorBrush)?.Color ?? Colors.White;
        if (dirty || ink != lastInk)
        {
            rasterizer ??= new HeadRasterizer(Model.Value);
            var rgb = (uint)(ink.R << 16 | ink.G << 8 | ink.B);
            rasterizer.Draw(width, height, current.Yaw, current.Pitch, rgb, pixels);
            bitmap.WritePixels(new Int32Rect(0, 0, width, height), pixels, width * sizeof(uint), 0);
            lastInk = ink;
            dirty = false;
        }
        context.DrawImage(bitmap, new Rect(0, 0, ActualWidth, ActualHeight));
    }

    private (float Yaw, float Pitch) DemoPose()
    {
        if (!SystemParameters.ClientAreaAnimation)
            return step switch { 2 => (20, 0), 4 => (-20, 0), 6 => (0, 20), 8 => (0, -20), _ => (0, 0) };

        var elapsed = animation.Elapsed.TotalSeconds;
        // Blend from the last displayed pose so advancing calibration never snaps the head.
        if (elapsed < .34)
        {
            var first = PoseAt(0);
            var blend = Ease(elapsed / .34);
            return (first.Yaw * blend + from.Yaw * (1 - blend),
                first.Pitch * blend + from.Pitch * (1 - blend));
        }
        return PoseAt((elapsed - .34) % 3.5);
    }

    private (float Yaw, float Pitch) PoseAt(double time)
    {
        if (step is 3 or 5 or 7 or 9)
        {
            var angle = 20 * (1 - Ease((time - .28) / .92) + Ease((time - 2.65) / .68));
            return step switch { 3 => (angle, 0), 5 => (-angle, 0), 7 => (0, angle), _ => (0, -angle) };
        }
        var turn = 20 * (Ease((time - .43) / .87) - Ease((time - 2.48) / .76));
        return step switch { 2 => (turn, 0), 4 => (-turn, 0), 6 => (0, turn), 8 => (0, -turn), _ => (0, 0) };
    }

    private static float Ease(double value)
    {
        var t = (float)Math.Clamp(value, 0, 1);
        return t * t * t * (t * (6 * t - 15) + 10);
    }
}
