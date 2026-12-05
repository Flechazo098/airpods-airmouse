using System.Buffers.Binary;
using System.ComponentModel;
using System.Diagnostics;
using System.Globalization;
using System.Net;
using System.Net.Sockets;
using System.Runtime.InteropServices;
using System.Text.Json;

internal static class Program
{
    public static int Main(string[] args)
    {
        Console.OutputEncoding = System.Text.Encoding.UTF8;
        if (args.Contains("--help"))
        {
            Console.WriteLine(
                "用法：AirPodsAirMouse [--format opentrack|json] [--port 4242] " +
                "[--gain 14] [--deadzone 0.2] [--swap] [--invert-x] [--invert-y] [--dry-run] [--seconds N]");
            return 0;
        }

        try
        {
            Run(Options.Parse(args));
            return 0;
        }
        catch (Exception error) when (error is ArgumentException or SocketException or Win32Exception)
        {
            Console.Error.WriteLine(error.Message);
            return 1;
        }
    }

    private static void Run(Options options)
    {
        using var socket = new Socket(AddressFamily.InterNetwork, SocketType.Dgram, ProtocolType.Udp)
        {
            ExclusiveAddressUse = true
        };
        socket.Bind(new IPEndPoint(IPAddress.Loopback, options.Port));

        using var hotkeys = options.DryRun ? null : new Hotkeys();
        using var stop = new CancellationTokenSource();
        if (options.Seconds > 0)
            stop.CancelAfter(TimeSpan.FromSeconds(options.Seconds));

        ConsoleCancelEventHandler cancel = (_, e) =>
        {
            e.Cancel = true;
            stop.Cancel();
        };
        Console.CancelKeyPress += cancel;

        var motion = new MotionMapper(options);
        var buffer = new byte[ushort.MaxValue];
        var enabled = options.DryRun;
        var poses = 0L;
        var invalid = 0L;
        var moves = 0L;
        var nextReport = TimeSpan.FromSeconds(1);
        var clock = Stopwatch.StartNew();
        Console.WriteLine($"监听 127.0.0.1:{options.Port} ({options.Format})");
        Console.WriteLine(options.DryRun
            ? "诊断模式，只计算移动量。Ctrl+C 退出。"
            : "已暂停。Ctrl+Alt+F8 启用或暂停，F9 归零，F10 退出（均需按住 Ctrl+Alt）。");
        try
        {
            while (!stop.IsCancellationRequested)
            {
                if (hotkeys is not null)
                {
                    while (hotkeys.TryRead(out var command))
                    {
                        if (command == Hotkeys.Quit)
                            return;
                        motion.Reset();
                        if (command == Hotkeys.Toggle)
                            enabled = !enabled;
                        Console.WriteLine(command == Hotkeys.Toggle
                            ? (enabled ? "已启用，等待下一帧姿态。" : "已暂停。")
                            : "下一帧姿态作为起点。");
                    }
                }

                if (!socket.Poll(15_000, SelectMode.SelectRead))
                    continue;
                var length = socket.Receive(buffer);
                if (!Pose.TryRead(buffer.AsMemory(0, length), options.Format, out var pose))
                {
                    invalid++;
                    continue;
                }

                poses++;
                var now = clock.Elapsed;
                (int X, int Y) move = enabled ? motion.Apply(pose, now) : default;
                if (move != default)
                {
                    if (!options.DryRun)
                        Native.Move(move.X, move.Y);
                    moves++;
                }
                if (options.DryRun && now >= nextReport)
                {
                    Console.WriteLine(FormattableString.Invariant(
                        $"姿态 {poses} 帧，移动 {moves} 帧，yaw={pose.Yaw:F2} pitch={pose.Pitch:F2} roll={pose.Roll:F2} Δ=({move.X},{move.Y})"));
                    nextReport = now + TimeSpan.FromSeconds(1);
                }
            }
        }
        finally
        {
            Console.CancelKeyPress -= cancel;
            Console.WriteLine($"姿态 {poses} 帧，移动 {moves} 帧，无效数据报 {invalid} 个。");
        }
    }
}

internal sealed record Options(string Format, int Port, double Gain, double Deadzone, bool Swap, bool InvertX,
    bool InvertY, bool DryRun, int Seconds)
{
    public static Options Parse(string[] args)
    {
        var values = new Dictionary<string, string>(StringComparer.Ordinal);
        for (var i = 0; i < args.Length; i++)
        {
            var option = args[i];
            if (option is "--swap" or "--invert-x" or "--invert-y" or "--dry-run")
                values[option] = "true";
            else if (option is "--format" or "--port" or "--gain" or "--deadzone" or "--seconds")
            {
                if (++i == args.Length)
                    throw new ArgumentException($"缺少参数值 {option}");
                values[option] = args[i];
            }
            else
                throw new ArgumentException($"未知参数 {option}，可运行 --help。");
        }

        var format = values.GetValueOrDefault("--format", "opentrack");
        if (format is not ("opentrack" or "json"))
            throw new ArgumentException("--format 支持 opentrack 和 json。");
        return new Options(format,
            ParseInt(values, "--port", format == "json" ? 4243 : 4242, 1, 65535),
            ParseDouble(values, "--gain", 14, 0.01, 100),
            ParseDouble(values, "--deadzone", 0.2, 0, 5),
            values.ContainsKey("--swap"), values.ContainsKey("--invert-x"), values.ContainsKey("--invert-y"),
            values.ContainsKey("--dry-run"), ParseInt(values, "--seconds", 0, 0, 86_400));
    }

    private static int ParseInt(Dictionary<string, string> values, string key, int fallback, int min, int max)
    {
        if (!values.TryGetValue(key, out var text))
            return fallback;
        if (!int.TryParse(text, NumberStyles.None, CultureInfo.InvariantCulture, out var value) || value < min || value > max)
            throw new ArgumentException($"{key} 必须在 {min} 到 {max} 之间。");
        return value;
    }

    private static double ParseDouble(Dictionary<string, string> values, string key, double fallback, double min, double max)
    {
        if (!values.TryGetValue(key, out var text))
            return fallback;
        if (!double.TryParse(text, NumberStyles.Float, CultureInfo.InvariantCulture, out var value) ||
            !double.IsFinite(value) || value < min || value > max)
            throw new ArgumentException($"{key} 必须在 {min} 到 {max} 之间。");
        return value;
    }
}

internal readonly record struct Pose(double Yaw, double Pitch, double Roll)
{
    public static bool TryRead(ReadOnlyMemory<byte> data, string format, out Pose pose)
    {
        pose = default;
        if (format == "opentrack")
        {
            if (data.Length != 48)
                return false;
            pose = new Pose(BinaryPrimitives.ReadDoubleLittleEndian(data.Span[24..]),
                BinaryPrimitives.ReadDoubleLittleEndian(data.Span[32..]),
                BinaryPrimitives.ReadDoubleLittleEndian(data.Span[40..]));
        }
        else
        {
            if (data.Length > 4096)
                return false;
            try
            {
                using var document = JsonDocument.Parse(data);
                var angles = document.RootElement;
                if (angles.ValueKind != JsonValueKind.Object)
                    return false;
                if (angles.TryGetProperty("euler_deg", out var euler))
                    angles = euler;
                if (!ReadAngle(angles, "yaw", out var yaw) || !ReadAngle(angles, "pitch", out var pitch) ||
                    !ReadAngle(angles, "roll", out var roll))
                    return false;
                pose = new Pose(yaw, pitch, roll);
            }
            catch (JsonException)
            {
                return false;
            }
        }
        return IsAngle(pose.Yaw) && IsAngle(pose.Pitch) && IsAngle(pose.Roll);
    }

    private static bool ReadAngle(JsonElement element, string name, out double value)
    {
        value = 0;
        return element.ValueKind == JsonValueKind.Object && element.TryGetProperty(name, out var angle) &&
            angle.ValueKind == JsonValueKind.Number && angle.TryGetDouble(out value);
    }

    private static bool IsAngle(double value) => double.IsFinite(value) && Math.Abs(value) <= 360;
}

internal sealed class MotionMapper(Options options)
{
    private static readonly TimeSpan Gap = TimeSpan.FromMilliseconds(350);
    private const double MaxStep = 35;
    private double yawBase, pitchBase, xRemainder, yRemainder;
    private TimeSpan? lastSample;

    public void Reset()
    {
        lastSample = null;
        xRemainder = 0;
        yRemainder = 0;
    }

    public (int X, int Y) Apply(Pose pose, TimeSpan now)
    {
        var yawStep = Math.IEEERemainder(pose.Yaw - yawBase, 360);
        var pitchStep = Math.IEEERemainder(pose.Pitch - pitchBase, 360);
        if (lastSample is null || now - lastSample.Value > Gap ||
            Math.Abs(yawStep) > MaxStep || Math.Abs(pitchStep) > MaxStep)
        {
            Reset();
            yawBase = pose.Yaw;
            pitchBase = pose.Pitch;
            lastSample = now;
            return default;
        }
        lastSample = now;

        var yaw = OutsideDeadzone(yawStep);
        var pitch = OutsideDeadzone(pitchStep);
        yawBase = Math.IEEERemainder(yawBase + yaw, 360);
        pitchBase = Math.IEEERemainder(pitchBase + pitch, 360);
        var (x, y) = options.Swap ? (pitch, yaw) : (yaw, pitch);
        return (ToPixels(x, options.InvertX, ref xRemainder),
            ToPixels(y, options.InvertY, ref yRemainder));
    }

    private double OutsideDeadzone(double step) =>
        Math.CopySign(Math.Max(0, Math.Abs(step) - options.Deadzone), step);

    private int ToPixels(double step, bool invert, ref double remainder)
    {
        var pixels = step * options.Gain * (invert ? -1 : 1) + remainder;
        var whole = (int)pixels;
        remainder = pixels - whole;
        return whole;
    }
}

internal sealed class Hotkeys : IDisposable
{
    public const int Toggle = 1, Recenter = 2, Quit = 3;
    private const uint CtrlAltNoRepeat = 0x4003;
    private readonly List<int> registered = [];

    public Hotkeys()
    {
        try
        {
            Register(Toggle, 0x77);
            Register(Recenter, 0x78);
            Register(Quit, 0x79);
        }
        catch
        {
            Dispose();
            throw;
        }
    }

    private void Register(int id, uint key)
    {
        if (!Native.RegisterHotKey(IntPtr.Zero, id, CtrlAltNoRepeat, key))
            throw new Win32Exception(Marshal.GetLastWin32Error());
        registered.Add(id);
    }

    public bool TryRead(out int command)
    {
        const uint wmHotKey = 0x0312;
        var found = Native.PeekMessage(out var message, IntPtr.Zero, wmHotKey, wmHotKey, 1);
        command = (int)message.WParam;
        return found;
    }

    public void Dispose()
    {
        foreach (var id in registered)
            Native.UnregisterHotKey(IntPtr.Zero, id);
        registered.Clear();
    }
}

internal static partial class Native
{
    [StructLayout(LayoutKind.Sequential)]
    internal struct Message
    {
        public IntPtr Window;
        public uint Id;
        public UIntPtr WParam;
        public IntPtr LParam;
        public uint Time;
        public int X, Y;
        public uint Private;
    }

    [StructLayout(LayoutKind.Sequential)]
    private struct Input
    {
        public uint Type;
        public MouseInput Mouse;
    }

    [StructLayout(LayoutKind.Sequential)]
    private struct MouseInput
    {
        public int X, Y;
        public uint MouseData, Flags, Time;
        public UIntPtr ExtraInfo;
    }

    [LibraryImport("user32.dll", SetLastError = true)]
    private static partial uint SendInput(uint count, in Input input, int size);

    [LibraryImport("user32.dll", SetLastError = true)]
    [return: MarshalAs(UnmanagedType.Bool)]
    internal static partial bool RegisterHotKey(IntPtr window, int id, uint modifiers, uint key);

    [LibraryImport("user32.dll")]
    [return: MarshalAs(UnmanagedType.Bool)]
    internal static partial bool UnregisterHotKey(IntPtr window, int id);

    [LibraryImport("user32.dll", EntryPoint = "PeekMessageW")]
    [return: MarshalAs(UnmanagedType.Bool)]
    internal static partial bool PeekMessage(out Message message, IntPtr window, uint min, uint max, uint flags);

    internal static void Move(int x, int y)
    {
        var input = new Input { Mouse = new MouseInput { X = x, Y = y, Flags = 1 } };
        if (SendInput(1, input, Marshal.SizeOf<Input>()) != 1)
            throw new Win32Exception(Marshal.GetLastWin32Error());
    }
}
