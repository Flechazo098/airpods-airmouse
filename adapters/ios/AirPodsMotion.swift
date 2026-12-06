import AVFAudio
import Combine
import CoreMotion
import CryptoKit
import MediaPlayer
import Network
import SwiftUI

@main
struct AirPodsMotionApp: App {
    var body: some Scene {
        WindowGroup { MotionView() }
    }
}

struct MotionView: View {
    @StateObject private var probe = MotionProbe()
    @Environment(\.scenePhase) private var scenePhase
    @AppStorage("receiverHost") private var receiverHost = ""
    @AppStorage("volumeControlsGain") private var volumeControlsGain = false
    @AppStorage("backgroundSampling") private var backgroundSampling = false
    @State private var receiverKey = ""

    var body: some View {
        NavigationStack {
            List {
                Section("姿态采样") {
                    Button(probe.isSampling ? "停止采样" : "开始采样") {
                        if probe.isSampling {
                            probe.stop()
                        } else {
                            probe.start(
                                host: receiverHost, key: receiverKey,
                                volumeControlsGain: volumeControlsGain, backgroundSampling: backgroundSampling
                            )
                        }
                    }
                    Text(probe.status)
                        .font(.footnote)
                        .foregroundStyle(.secondary)
                    LabeledContent("采样率", value: "\(probe.sample.hz.formatted(.number.precision(.fractionLength(1)))) Hz")
                        .monospacedDigit()
                    LabeledContent("总帧数", value: probe.sample.count.formatted())
                        .monospacedDigit()
                    LabeledContent("偏航 / 俯仰 / 横滚", value: "\(degrees(probe.sample.yaw)) / \(degrees(probe.sample.pitch)) / \(degrees(probe.sample.roll))")
                        .monospacedDigit()
                    Toggle("锁屏后继续采样", isOn: $backgroundSampling)
                        .disabled(probe.isSampling)
                }
                Section("电脑接收端 · UDP 4245") {
                    TextField("电脑 IP，可留空只采样", text: $receiverHost)
                        .keyboardType(.URL)
                        .textInputAutocapitalization(.never)
                        .autocorrectionDisabled()
                        .disabled(probe.isSampling)
                    SecureField("与电脑相同的连接密钥", text: $receiverKey)
                        .textInputAutocapitalization(.never)
                        .autocorrectionDisabled()
                        .disabled(probe.isSampling)
                    if !probe.networkStatus.isEmpty { Text(probe.networkStatus) }
                }
                Section("AirPods 耳柄") {
                    if probe.stemMediaActive {
                        Button("关闭耳柄按压") { probe.stopStemMedia() }
                    } else {
                        Button("启用耳柄按压") { probe.startSilentStemMedia() }
                            .disabled(!probe.isSampling || receiverHost.isEmpty)
                    }
                    if !probe.stemStatus.isEmpty { Text(probe.stemStatus) }
                    Toggle("用系统音量变化调灵敏度", isOn: $volumeControlsGain)
                        .disabled(probe.isSampling)
                }
                Section("鼠标操作") {
                    Button("左键") { probe.queue(.leftClick) }
                    Button("右键") { probe.queue(.rightClick) }
                    Button("切换头部滚动") { probe.queue(.toggleScroll) }
                    HStack {
                        Button("降低灵敏度") { probe.queue(.gainDown) }
                        Button("提高灵敏度") { probe.queue(.gainUp) }
                    }
                    .buttonStyle(.bordered)
                }
                .disabled(!probe.isSampling || receiverHost.isEmpty)
            }
            .navigationTitle("AirPods Motion")
            .onChange(of: scenePhase) { _, phase in
                if phase == .background { probe.enterBackground() }
            }
        }
    }

    private func degrees(_ radians: Double) -> String {
        "\((radians * 180 / .pi).formatted(.number.precision(.fractionLength(1))))°"
    }
}

private struct MotionSample: Sendable {
    var count = 0
    var yaw = 0.0
    var pitch = 0.0
    var roll = 0.0
    var hz = 0.0
}

private enum RemoteAction: String, Encodable, Sendable {
    case leftClick = "left_click", rightClick = "right_click"
    case gainUp = "gain_up", gainDown = "gain_down"
    case toggleScroll = "toggle_scroll"
}

private struct PosePacket: Encodable {
    let t_us: UInt64
    let quaternion: [Double]
    let omega_rad_s: [Double]?
    let linear_acceleration_g: [Double]?
    let sensor: String?
}

private struct ActionPacket: Encodable {
    let action_id: UInt64
    let action: RemoteAction
}

@MainActor
private final class MotionProbe: ObservableObject {
    @Published private(set) var status = "请连接并戴上 AirPods，再开始采样。"
    @Published private(set) var isSampling = false
    @Published private(set) var sample = MotionSample()
    @Published private(set) var networkStatus = ""
    @Published private(set) var stemStatus = ""
    @Published private(set) var stemMediaActive = false

    private let manager = CMHeadphoneMotionManager()
    private var session = 0
    private var previousSample = MotionSample()
    private var lastDisplayTime: TimeInterval?
    private var rateStart: TimeInterval?
    private var rateCount = 0
    private var connection: NWConnection?
    private var networkKey: SymmetricKey?
    private let encoder = JSONEncoder()
    private var networkReady = false
    private var writesInFlight = 0
    private var volumeObservation: NSKeyValueObservation?
    private var actionsInFlight = 0
    private var lastActionID: UInt64 = 0
    private var audio: AVAudioPlayer?
    private var mediaTargets: [(command: MPRemoteCommand, target: Any, wasEnabled: Bool)] = []
    private var stemGeneration = 0
    private var backgroundRequested = false
    private var backgroundAudio: AVAudioPlayer?

    func start(host: String, key: String, volumeControlsGain: Bool, backgroundSampling: Bool) {
        let host = host.trimmingCharacters(in: .whitespacesAndNewlines)
        if !host.isEmpty {
            guard IPv4Address(host) != nil || IPv6Address(host) != nil else {
                status = "请输入电脑的 IPv4 或 IPv6 地址。"
                return
            }
            guard key.utf8.count >= 16, key.utf8.allSatisfy({ (33...126).contains($0) }) else {
                status = "连接密钥至少需要 16 个 ASCII 非空格字符。"
                return
            }
        }
        guard manager.isDeviceMotionAvailable else {
            status = "当前没有可用的耳机姿态。请确认 AirPods 已连接到这台 iPhone。"
            return
        }

        session += 1
        let activeSession = session
        sample = MotionSample()
        previousSample = MotionSample()
        lastDisplayTime = nil
        rateStart = nil
        rateCount = 0
        isSampling = true
        backgroundRequested = backgroundSampling
        if backgroundRequested { startBackgroundAudio() }
        UIApplication.shared.isIdleTimerDisabled = !backgroundRequested
        status = "等待首帧…"
        networkStatus = ""
        if !host.isEmpty {
            startSending(to: host, key: key, session: activeSession)
            if volumeControlsGain {
                volumeObservation = AVAudioSession.sharedInstance().observe(\.outputVolume, options: [.old, .new]) {
                    [weak self] _, change in
                    guard let old = change.oldValue, let new = change.newValue, abs(new - old) > 0.001 else { return }
                    let action = new > old ? RemoteAction.gainUp : RemoteAction.gainDown
                    Task { @MainActor in
                        guard let self, self.isSampling, self.session == activeSession else { return }
                        self.queue(action)
                    }
                }
            }
        }

        manager.startDeviceMotionUpdates(to: .main) { [weak self] motion, error in
            let message = error?.localizedDescription
            // Core Motion delivers this handler on the main operation queue.
            MainActor.assumeIsolated {
                guard let self, self.isSampling, self.session == activeSession else { return }
                if let message {
                    self.stop()
                    self.status = message
                } else if let motion {
                    self.send(motion)
                    self.record(motion)
                }
            }
        }
    }

    func stop() {
        manager.stopDeviceMotionUpdates()
        backgroundRequested = false
        stopStemMedia()
        stopBackgroundAudio()
        UIApplication.shared.isIdleTimerDisabled = false
        volumeObservation = nil
        actionsInFlight = 0
        connection?.cancel()
        connection = nil
        networkKey = nil
        networkReady = false
        writesInFlight = 0
        networkStatus = ""
        sample = previousSample
        isSampling = false
        status = "采样已停止。"
    }

    func enterBackground() {
        guard isSampling else { return }
        if backgroundRequested && (backgroundAudio?.isPlaying == true || audio?.isPlaying == true) {
            return
        }
        stop()
    }

    private func startBackgroundAudio() {
        do {
            guard let asset = Bundle.main.url(forResource: "silence", withExtension: "wav") else {
                throw CocoaError(.fileNoSuchFile)
            }
            let player = try AVAudioPlayer(contentsOf: asset)
            let session = AVAudioSession.sharedInstance()
            try session.setCategory(.playback, mode: .default, options: .mixWithOthers)
            try session.setActive(true)
            player.numberOfLoops = -1
            guard player.play() else {
                try? session.setActive(false)
                throw CocoaError(.fileReadUnknown)
            }
            backgroundAudio = player
        } catch {
            backgroundRequested = false
            stemStatus = "后台音频启动失败 · \(error.localizedDescription)"
        }
    }

    private func stopBackgroundAudio() {
        guard let backgroundAudio else { return }
        backgroundAudio.stop()
        self.backgroundAudio = nil
        try? AVAudioSession.sharedInstance().setActive(false, options: .notifyOthersOnDeactivation)
    }

    func startSilentStemMedia() {
        guard isSampling, connection != nil, !stemMediaActive else { return }
        guard let file = Bundle.main.url(forResource: "silence", withExtension: "wav") else {
            stemStatus = "找不到内置静音音轨。"
            return
        }
        let session = AVAudioSession.sharedInstance()
        do {
            let player = try AVAudioPlayer(contentsOf: file)
            stopBackgroundAudio()
            try session.setCategory(.playback, mode: .default)
            try session.setActive(true)
            audio = player
            player.numberOfLoops = -1
            stemMediaActive = true
            stemGeneration += 1
            let generation = stemGeneration
            let commands = MPRemoteCommandCenter.shared()
            for (command, action) in [
                (commands.togglePlayPauseCommand, RemoteAction.leftClick),
                (commands.playCommand, .leftClick),
                (commands.pauseCommand, .leftClick),
                (commands.nextTrackCommand, .rightClick)
            ] {
                let enabled = command.isEnabled
                command.isEnabled = true
                let target = command.addTarget { [weak self] _ in
                    Task { @MainActor in
                        guard let self, self.stemMediaActive, self.stemGeneration == generation else { return }
                        self.queue(action)
                        self.stemStatus = action == .leftClick ? "收到单按 · 左键" : "收到双按 · 右键"
                    }
                    return .success
                }
                mediaTargets.append((command, target, enabled))
            }
            MPNowPlayingInfoCenter.default().nowPlayingInfo = [
                MPMediaItemPropertyTitle: "AirPods Motion",
                MPMediaItemPropertyArtist: "AirPods Motion",
                MPMediaItemPropertyPlaybackDuration: player.duration,
                MPNowPlayingInfoPropertyPlaybackRate: 1.0
            ]
            guard player.play() else {
                stopStemMedia()
                stemStatus = "无法启动静音音轨，耳柄按压未启用。"
                return
            }
            stemStatus = "单按左键，双按右键。"
        } catch {
            if backgroundRequested { startBackgroundAudio() }
            stemStatus = "无法启用耳柄按压 · \(error.localizedDescription)"
        }
    }

    func stopStemMedia() {
        guard stemMediaActive else { return }
        stemMediaActive = false
        for registration in mediaTargets {
            registration.command.removeTarget(registration.target)
            registration.command.isEnabled = registration.wasEnabled
        }
        mediaTargets.removeAll()
        MPNowPlayingInfoCenter.default().nowPlayingInfo = nil
        audio?.stop()
        audio = nil
        try? AVAudioSession.sharedInstance().setActive(false, options: .notifyOthersOnDeactivation)
        stemStatus = ""
        if backgroundRequested { startBackgroundAudio() }
    }

    private func startSending(to host: String, key: String, session activeSession: Int) {
        let connection = NWConnection(host: NWEndpoint.Host(host), port: 4245, using: .udp)
        networkKey = SymmetricKey(data: Data(key.utf8))
        self.connection = connection
        networkStatus = "正在准备发送…"
        connection.stateUpdateHandler = { [weak self] state in
            MainActor.assumeIsolated {
                guard let self, self.isSampling, self.session == activeSession else { return }
                self.networkReady = false
                switch state {
                case .ready:
                    self.networkReady = true
                    self.networkStatus = "UDP 已就绪，请在电脑端确认收帧。"
                case .waiting(let error), .failed(let error):
                    self.networkStatus = "网络发送不可用 · \(error.localizedDescription)"
                default:
                    break
                }
            }
        }
        connection.start(queue: .main)
    }

    func queue(_ action: RemoteAction) {
        guard networkReady, actionsInFlight < 8, let connection, let networkKey else { return }
        let wallTime = UInt64(Date().timeIntervalSince1970 * 1000)
        lastActionID = max(wallTime, lastActionID + 1)
        let packet = ActionPacket(action_id: lastActionID, action: action)
        guard let datagram = signedDatagram(packet, key: networkKey) else { return }
        let activeSession = session
        actionsInFlight += 1
        connection.send(content: datagram, completion: .idempotent)
        Task { @MainActor [weak self] in
            for _ in 0..<2 {
                try? await Task.sleep(for: .milliseconds(12))
                guard let self, self.isSampling, self.session == activeSession else { return }
                if self.networkReady { connection.send(content: datagram, completion: .idempotent) }
            }
            if let self, self.isSampling, self.session == activeSession { self.actionsInFlight -= 1 }
        }
    }

    private func signedDatagram<T: Encodable>(_ packet: T, key: SymmetricKey) -> Data? {
        guard let payload = try? encoder.encode(packet) else { return nil }
        var datagram = Data(HMAC<SHA256>.authenticationCode(for: payload, using: key))
        datagram.append(payload)
        return datagram
    }

    private func send(_ motion: CMDeviceMotion) {
        guard networkReady, writesInFlight < 2, let connection, let networkKey else { return }
        let microseconds = motion.timestamp * 1_000_000
        guard let time = UInt64(exactly: microseconds.rounded(.down)) else { return }
        let quaternion = motion.attitude.quaternion
        let gyro = motion.rotationRate
        let rate = [gyro.x, gyro.y, gyro.z]
        let acceleration = [motion.userAcceleration.x, motion.userAcceleration.y, motion.userAcceleration.z]
        let sensor: String?
        switch motion.sensorLocation {
        case .headphoneLeft: sensor = "left"
        case .headphoneRight: sensor = "right"
        default: sensor = nil
        }
        // Match the device-to-reference convention of the macOS bridge.
        let pose = PosePacket(
            t_us: time, quaternion: [-quaternion.x, -quaternion.y, -quaternion.z, quaternion.w],
            omega_rad_s: rate.allSatisfy(\.isFinite) ? rate : nil,
            linear_acceleration_g: acceleration.allSatisfy(\.isFinite) ? acceleration : nil, sensor: sensor
        )
        guard let datagram = signedDatagram(pose, key: networkKey) else { return }

        writesInFlight += 1
        let activeSession = session
        connection.send(content: datagram, completion: .contentProcessed { [weak self] error in
            MainActor.assumeIsolated {
                guard let self, self.isSampling, self.session == activeSession else { return }
                self.writesInFlight = max(0, self.writesInFlight - 1)
                if let error { self.networkStatus = "发送失败 · \(error.localizedDescription)" }
            }
        })
    }

    private func record(_ motion: CMDeviceMotion) {
        let timestamp = motion.timestamp
        previousSample.count += 1
        rateCount += 1
        if let start = rateStart, timestamp - start >= 1 {
            previousSample.hz = Double(rateCount) / (timestamp - start)
            rateCount = 0
            rateStart = timestamp
        } else if rateStart == nil {
            rateStart = timestamp
            rateCount = 0
        }
        // Compute display readouts at 5 Hz; every motion sample can still be sent.
        if let lastDisplayTime, timestamp - lastDisplayTime < 0.2 { return }
        if lastDisplayTime == nil { status = "正在接收姿态数据。" }
        lastDisplayTime = timestamp
        previousSample.yaw = motion.attitude.yaw
        previousSample.pitch = motion.attitude.pitch
        previousSample.roll = motion.attitude.roll
        sample = previousSample
    }
}
