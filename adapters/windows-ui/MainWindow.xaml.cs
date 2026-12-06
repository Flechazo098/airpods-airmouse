using System.Diagnostics;
using System.IO;
using System.Net;
using System.Text;
using System.Text.Json;
using System.Text.Json.Serialization;
using System.Windows;
using System.Windows.Input;
using System.Windows.Threading;

namespace AirPodsCalibration;

public partial class MainWindow : Window
{
    private readonly DispatcherTimer timer = new() { Interval = TimeSpan.FromMilliseconds(33) };
    private readonly string? root;
    private readonly string address;
    private readonly string? keyFile;
    private readonly bool direct;
    private readonly bool stemClicks;
    private readonly string? bluetoothAddress;
    private Process? receiver;
    private ReceiverState state = new();
    private string? failure;
    private string? childError;
    private bool closed;
    private bool refreshing;

    public MainWindow()
    {
        InitializeComponent();
        var args = Environment.GetCommandLineArgs().Skip(1).ToArray();
        direct = args.Length is >= 2 and <= 4 && args[1] == "--direct";
        root = direct || args.Length == 3 ? Path.GetFullPath(args[0]) : null;
        address = !direct && args.Length == 3 ? args[1] : "127.0.0.1";
        keyFile = !direct && args.Length == 3 ? Path.GetFullPath(args[2]) : null;
        stemClicks = direct && args[^1] == "--stem-clicks";
        bluetoothAddress = direct && args.Length > (stemClicks ? 3 : 2) ? args[2] : null;
        SourceInitialized += (_, _) => AcrylicBackdrop.Attach(this);
        timer.Tick += (_, _) => RenderState();
        Loaded += async (_, _) =>
        {
            RenderState();
            timer.Start();
            await RestartReceiver();
        };
        Closed += (_, _) =>
        {
            closed = true;
            timer.Stop();
            if (receiver is null) return;
            // The Rust process exits when it receives quit or its input closes.
            try { receiver.StandardInput.WriteLine("quit"); }
            catch (IOException) { }
            receiver.Dispose();
        };
    }

    private async void StartClicked(object sender, RoutedEventArgs e) => await RestartReceiver();

    private void ResetClicked(object sender, RoutedEventArgs e) => Send("recalibrate");

    private void ToggleClicked(object sender, RoutedEventArgs e) => Send("toggle");

    private void CancelClicked(object sender, RoutedEventArgs e) => Close();

    private void HandlePreviewKeyDown(object sender, KeyEventArgs e)
    {
        if (e.Key != Key.Escape) return;
        e.Handled = true;
        Close();
    }

    private async Task RestartReceiver()
    {
        if (refreshing || closed) return;
        refreshing = true;
        StartButton.IsEnabled = false;
        failure = null;
        childError = null;
        state = new ReceiverState();
        var old = receiver;
        receiver = null;
        try
        {
            if (old is not null)
            {
                try
                {
                    if (!old.HasExited)
                    {
                        old.StandardInput.WriteLine("quit");
                        using var limit = new CancellationTokenSource(TimeSpan.FromSeconds(2));
                        try { await old.WaitForExitAsync(limit.Token); }
                        catch (OperationCanceledException) { old.Kill(); await old.WaitForExitAsync(); }
                    }
                }
                finally { old.Dispose(); }
            }
            if (closed) return;
            if (root is null)
                throw new ArgumentException("请通过项目的 Windows 校准启动脚本打开本窗口。");

            var executable = Path.Combine(root, "target", "release", "airpods-airmouse.exe");
            if (!File.Exists(executable)) throw new FileNotFoundException("找不到编译好的 Rust 接收端。");
            var start = new ProcessStartInfo(executable)
            {
                WorkingDirectory = root,
                UseShellExecute = false,
                CreateNoWindow = true,
                RedirectStandardInput = true,
                RedirectStandardOutput = true,
                RedirectStandardError = true,
                StandardOutputEncoding = Encoding.UTF8,
                StandardErrorEncoding = Encoding.UTF8
            };
            foreach (var arg in new[] { "--ui", "--control", "--input", direct ? "bluetooth" : "raw" })
                start.ArgumentList.Add(arg);
            if (direct && bluetoothAddress is not null)
            {
                start.ArgumentList.Add("--bluetooth-address");
                start.ArgumentList.Add(bluetoothAddress);
            }
            if (stemClicks) start.ArgumentList.Add("--stem-clicks");
            if (Environment.GetEnvironmentVariable("AIRMOUSE_SCREEN_CM") is { Length: > 0 } dimensions)
            {
                start.ArgumentList.Add("--screen-cm");
                start.ArgumentList.Add(dimensions);
            }
            if (!direct)
            {
                if (keyFile is null || !IPAddress.TryParse(address, out var ip))
                    throw new ArgumentException("请检查接收地址和密钥文件路径。");
                start.ArgumentList.Add("--listen");
                start.ArgumentList.Add(address);
                if (!IPAddress.IsLoopback(ip))
                    start.Environment["AIRPODS_AIRMOUSE_KEY"] = File.ReadAllText(keyFile).Trim();
            }
            var process = Process.Start(start) ?? throw new InvalidOperationException("接收端启动失败。");
            receiver = process;
            _ = ReadState(process);
            _ = ReadErrors(process);
        }
        catch (Exception error) when (error is IOException or InvalidOperationException or ArgumentException or System.ComponentModel.Win32Exception)
        {
            failure = error.Message;
        }
        finally
        {
            refreshing = false;
            StartButton.IsEnabled = true;
        }
    }

    private async Task ReadState(Process process)
    {
        try
        {
            while (await process.StandardOutput.ReadLineAsync() is { } line)
            {
                if (closed || receiver != process) break;
                if (line.StartsWith("@ui ", StringComparison.Ordinal))
                    state = JsonSerializer.Deserialize<ReceiverState>(line.AsSpan(4)) ?? new ReceiverState();
            }
            if (!closed && receiver == process)
            {
                await process.WaitForExitAsync();
                // Give the error stream a chance to deliver the startup failure.
                await Task.Delay(70);
                if (receiver == process) failure = childError ?? $"接收端已退出（{process.ExitCode}）。";
            }
        }
        catch (Exception error) when (error is IOException or InvalidOperationException or JsonException)
        {
            if (receiver == process && !closed) failure = error.Message;
        }
    }

    private async Task ReadErrors(Process process)
    {
        try
        {
            while (await process.StandardError.ReadLineAsync() is { } line)
                if (receiver == process && line.Length > 0) childError ??= line;
        }
        catch (Exception error) when (error is IOException or InvalidOperationException) { }
    }

    private void Send(string command)
    {
        try { receiver?.StandardInput.WriteLine(command); }
        catch (IOException) { failure = "接收端没有响应，请重新启动。"; }
        catch (InvalidOperationException) { failure = "接收端已停止，请重新启动。"; }
    }

    private void RenderState()
    {
        var connected = state.Connected && failure is null;
        var ready = state.Ready && failure is null;
        var calibrating = connected && !ready;
        Connection.Text = connected ? $"正在收帧  ·  {state.Hz:0} Hz" : "等待连接";
        if (failure is not null) Connection.Text = "接收端停止";
        HoldProgress.Value = Math.Clamp(state.Progress, 0, 1);
        HoldProgress.Visibility = calibrating ? Visibility.Visible : Visibility.Collapsed;
        StartButton.Visibility = connected ? Visibility.Collapsed : Visibility.Visible;
        ResetButton.Visibility = connected ? Visibility.Visible : Visibility.Collapsed;
        ResetButton.IsEnabled = receiver is not null && failure is null && !refreshing;
        ToggleButton.IsEnabled = ready && connected;
        ToggleButton.Content = state.Active ? "暂停飞鼠" : "启用飞鼠";
        CancelButton.Content = state.Active ? "关闭" : "取消";
        var step = calibrating ? state.Step : 0;
        StepCount.Text = calibrating ? $"步骤 {state.Step} / {state.Total}"
            : ready && (!direct || stemClicks) ? $"灵敏度  {state.Gain:P0}" : "";
        if (failure is not null)
        {
            StepTitle.Text = "接收端未运行";
            Instructions.Text = failure;
        }
        else if (!connected)
        {
            StepTitle.Text = "等待 AirPods 姿态";
            Instructions.Text = direct
                ? "在 Windows 蓝牙设置里连接 AirPods，戴上两只耳机。"
                : $"让 iPhone 在同一 Wi‑Fi 下连接到 {address}:4245，然后在 AirPods Motion 点「开始采样」。";
        }
        else if (ready)
        {
            StepTitle.Text = "校准完成";
            Instructions.Text = state.Active
                ? stemClicks ? "转头移动光标，耳柄上下滑调灵敏度。" : "现在可以用头部移动光标。"
                : "点「启用飞鼠」或按 Ctrl+Alt+F8 开始。";
        }
        else
        {
            StepTitle.Text = step switch
            {
                2 => "向右转头", 4 => "向左转头", 6 => "抬头看上方", 8 => "低头看下方",
                3 or 5 or 7 or 9 => "回到正中", _ => "平视屏幕中心"
            };
            Instructions.Text = step switch
            {
                2 => "向自己的右边转约 15–20°。保持水平，到位后停住。",
                4 => "向自己的左边转约 15–20°。保持水平，到位后停住。",
                6 => "缓慢抬头约 15–20°。保持左右朝向，到位后停住。",
                8 => "缓慢低头约 15–20°。保持左右朝向，到位后停住。",
                _ => "看向屏幕中心，保持头部稳定，等到下一步出现。"
            };
        }
        HoldStatus.Text = calibrating
            ? state.Progress > 0 ? $"保持姿势　{state.Progress:P0}" : "等动作到位"
            : "";
        DemoCaption.Visibility = calibrating ? Visibility.Visible : Visibility.Hidden;

        PoseDemo.ShowStep(step);
        MotionArrow.Text = step switch { 2 => "→", 4 => "←", 6 => "↑", 8 => "↓", 3 or 5 or 7 or 9 => "↶", _ => ready ? "✓" : "" };
    }

    private sealed record ReceiverState(
        [property: JsonPropertyName("connected")] bool Connected = false,
        [property: JsonPropertyName("ready")] bool Ready = false,
        [property: JsonPropertyName("active")] bool Active = false,
        [property: JsonPropertyName("step")] int Step = 1,
        [property: JsonPropertyName("total")] int Total = 9,
        [property: JsonPropertyName("progress")] double Progress = 0,
        [property: JsonPropertyName("hz")] double Hz = 0,
        [property: JsonPropertyName("gain")] double Gain = 1);
}
