using System.Runtime.InteropServices;
using System.Windows;
using System.Windows.Interop;
using System.Windows.Media;
using System.Windows.Threading;

namespace AirPodsCalibration;

internal static partial class AcrylicBackdrop
{
    private const int DwmCornerPreference = 33;
    private const int DwmBorderColor = 34;
    private const int DwmSystemBackdropType = 38;
    private const int RoundCorners = 2;
    private const int NoBorderColor = unchecked((int)0xFFFFFFFE);
    private const int NoBackdrop = 1;
    private const int TransientWindowBackdrop = 3;

    private const int SettingsChanged = 0x001A;
    private const int ThemeChanged = 0x031A;
    private const int CompositionChanged = 0x031E;

    internal static void Attach(Window window)
    {
        if (PresentationSource.FromVisual(window) is not HwndSource source) return;
        // The Fluent theme reapplies its default backdrop on startup and theme changes.
        void ScheduleRefresh() => window.Dispatcher.BeginInvoke(DispatcherPriority.ContextIdle,
            new Action(() => Apply(window, source)));

        source.AddHook((IntPtr hwnd, int message, IntPtr wParam, IntPtr lParam, ref bool handled) =>
        {
            if (message is SettingsChanged or ThemeChanged or CompositionChanged) ScheduleRefresh();
            return IntPtr.Zero;
        });
        Apply(window, source);
        ScheduleRefresh();
    }

    private static void Apply(Window window, HwndSource source)
    {
        if (source.IsDisposed || source.CompositionTarget is not { } target) return;
        var handle = source.Handle;
        var acrylic = false;
        if (OperatingSystem.IsWindowsVersionAtLeast(10, 0, 22000))
        {
            SetAttribute(handle, DwmCornerPreference, RoundCorners);
            SetAttribute(handle, DwmBorderColor, NoBorderColor);
        }

        if (OperatingSystem.IsWindowsVersionAtLeast(10, 0, 22621))
        {
            var fullFrame = new Margins { Left = -1, Right = -1, Top = -1, Bottom = -1 };
            acrylic = !SystemParameters.HighContrast
                && DwmExtendFrameIntoClientArea(handle, in fullFrame) == 0
                && SetAttribute(handle, DwmSystemBackdropType, TransientWindowBackdrop);
            if (!acrylic)
            {
                var emptyFrame = new Margins();
                SetAttribute(handle, DwmSystemBackdropType, NoBackdrop);
                DwmExtendFrameIntoClientArea(handle, in emptyFrame);
            }
        }

        if (acrylic)
        {
            target.BackgroundColor = Colors.Transparent;
            window.Background = Brushes.Transparent;
        }
        else
        {
            target.BackgroundColor = SystemColors.WindowColor;
            window.SetResourceReference(Window.BackgroundProperty, "WindowBackground");
        }
    }

    private static bool SetAttribute(IntPtr handle, int attribute, int value) =>
        DwmSetWindowAttribute(handle, attribute, in value, sizeof(int)) == 0;

    [StructLayout(LayoutKind.Sequential)]
    private struct Margins
    {
        public int Left;
        public int Right;
        public int Top;
        public int Bottom;
    }

    [LibraryImport("dwmapi.dll")]
    private static partial int DwmSetWindowAttribute(IntPtr hwnd, int attribute, in int value, int size);

    [LibraryImport("dwmapi.dll")]
    private static partial int DwmExtendFrameIntoClientArea(IntPtr hwnd, in Margins margins);
}
