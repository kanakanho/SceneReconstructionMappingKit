//
//  PeerCoordinateSolver.swift
//  SceneReconstructionMappingKit
//

import Foundation
import Observation
import simd

/// 空間メッシュを使って、ほかの端末のワールド座標から自端末のワールド座標への変換を推定する。
///
/// 共有座標もホストもない。全員が自分のメッシュを（自分のワールド座標のまま）配り、
/// 各端末は受け取った相手ごとに「相手の座標 → 自端末の座標」(`localFromPeer`) を推定する。
///
/// コンテンツは置いた端末（持ち主）のワールド座標で持ち、ほかの端末は `localFromPeer(持ち主)` を掛けて表示する。
/// こうすると置いた本人の画面では補正の影響を受けず、同じ人が置いたもの同士は常に同じ変換で動く。
///
/// 継続的な処理は必要なものだけ始める。
/// - `startPublishing()`: 自端末のメッシュの変化を一定間隔で配る
/// - `startRefinement()`: 受け取ったメッシュで、相手ごとの変換を一定間隔で補正する
///
/// どちらも始めなければ、`flushOutgoing()` / `sendFullSync(to:)` と `align(with:)` を任意のタイミングで呼ぶだけで使える。
///
/// 重い処理（位置合わせ、メッセージのエンコード・デコード）はメインスレッドの外で行う。
/// 端末の発見・接続・離脱の検出はアプリが行う。端末はアプリが `receive(_:from:)` に渡す名前で区別する。
@MainActor
@Observable
public final class PeerCoordinateSolver {
    public enum Status: Sendable, Equatable {
        /// まだ位置合わせしていない
        case idle
        /// 位置合わせに必要なメッシュが揃っていない
        case waitingForMesh
        /// 初回の位置合わせ（大域探索）中
        case searching
        /// 位置合わせ済み
        case tracking
        /// 位置合わせ済みだが、直近の補正が続けて棄却されている
        case degraded
    }

    /// 変換のどちらを使うか
    public enum TransformSource: Sendable {
        /// 画面に出している（平滑化された）変換。ユーザーが見ている位置と一致する
        case presented
        /// 最新の推定値。物理的にはこちらがより正確
        case estimated
    }

    /// 相手 1 台との位置合わせの状態
    public struct PeerAlignment: Sendable {
        public internal(set) var status: Status = .idle
        /// 推定値（相手の端末の座標 → 自端末の座標）。未推定なら `nil`
        public internal(set) var estimatedLocalFromPeer: simd_float4x4?
        /// 直近の位置合わせの結果（棄却されたものも含む）。`referenceFromLocal` は「相手の座標 ← 自端末の座標」
        public internal(set) var lastResult: AlignmentResult?
        /// 直近の採否
        public internal(set) var lastDecision: AlignmentDecision?
    }

    public struct Configuration: Sendable {
        public var registration = RegistrationConfiguration()
        public var acceptance = AlignmentAcceptancePolicy()
        public var smoothing = TransformSmoother.Configuration()
        /// 自端末のメッシュの変化を配る間隔（`startPublishing()` したとき）
        public var publishInterval: Duration = .seconds(1)
        /// 継続的な補正の間隔（`startRefinement()` したとき）。1 回の間隔で、補正が必要な相手を順に 1 台ずつ合わせる
        public var refinementInterval: Duration = .seconds(2)
        /// メッシュに変化がなくても補正する間隔
        public var maximumRefinementInterval: Duration = .seconds(10)
        /// 補正がこの回数続けて棄却されたら、大域探索からやり直す
        public var relocalizeAfterFailures = 6
        /// 指定すると、注目点からこの半径 (m) 以内の自端末メッシュだけで補正する（ユーザーの周囲を優先して合わせる）
        public var refinementRadius: Float?
        /// 継続的な補正の優先度。描画やユーザー操作に CPU を譲るため、既定は低め
        public var refinementPriority: TaskPriority = .utility

        public init() {}
    }

    // MARK: 公開状態

    public var configuration: Configuration {
        didSet { presentation.setConfiguration(configuration.smoothing) }
    }
    public var localMap: SpatialMeshMap { exchange.localMap }
    /// 受け取った相手のメッシュ（相手のワールド座標）
    public var remoteMaps: [String: SpatialMeshMap] { exchange.remoteMaps }
    /// 相手ごとの位置合わせの状態
    public private(set) var alignments: [String: PeerAlignment] = [:]
    /// 送信・受信の処理待ちのメッセージがある
    public var hasPendingMessages: Bool { exchange.hasPendingMessages }
    /// 自端末のワールド座標（ARKit セッション）の識別子。相手のメッセージにはこれが入る
    public private(set) var localSessionID: UUID

    /// 表示用の変換。どのスレッドからでも使える（Metal の描画スレッドなど）
    @ObservationIgnored public let presentation: PeerTransformPresentation

    /// 動きを測る注目点（自端末座標）。`nil` ならローカルマップの中心。デバイスの位置を入れると、ユーザーの周りほど正確に追従する
    public var presentationPivot: SIMD3<Float>? {
        get { presentation.pivot }
        set { presentation.pivot = newValue }
    }

    // MARK: コールバック

    /// メッセージの送信。アプリの通信路で `destination` に送る。エンコードはメインスレッドの外で済ませてから、メインスレッドで呼ばれる
    public var send: (@MainActor (Data, MeshSyncDestination) -> Void)? {
        get { exchange.send }
        set { exchange.send = newValue }
    }
    /// 相手が ARKit セッションを開き直した（ワールド座標が変わった）。その相手の推定値はリセットされ、
    /// 相手が古いワールド座標で置いたコンテンツの位置は意味を持たなくなる
    @ObservationIgnored public var onPeerSessionChanged: (@MainActor (_ peer: String) -> Void)?
    /// 受け取ったデータを復号できなかった（エラーと送り手の名前）
    public var onReceiveError: (@MainActor (any Error, String) -> Void)? {
        get { exchange.onReceiveError }
        set { exchange.onReceiveError = newValue }
    }

    // MARK: 内部状態

    private struct PeerState {
        var filter = AlignmentFilter()
        var consecutiveFailures = 0
        var lastAlignment: (local: UInt64, remote: UInt64, time: ContinuousClock.Instant)?
        var isAligning = false
        /// リセットのたびに変わる。位置合わせの途中でリセットされたら、その結果を捨てる
        var epoch: UInt64 = 0
    }

    @ObservationIgnored private let exchange: MeshExchange
    @ObservationIgnored private var states: [String: PeerState] = [:]
    @ObservationIgnored private var publishTask: Task<Void, Never>?
    @ObservationIgnored private var refinementTask: Task<Void, Never>?
    @ObservationIgnored private var nextEpoch: UInt64 = 1

    /// 取りこぼしで全量同期を頼み直す最短の間隔（テストで変える）
    var fullSyncRequestInterval: Duration {
        get { exchange.fullSyncRequestInterval }
        set { exchange.fullSyncRequestInterval = newValue }
    }

    public init(configuration: Configuration = .init()) {
        self.configuration = configuration
        presentation = PeerTransformPresentation(configuration: configuration.smoothing)
        let sessionID = UUID()
        localSessionID = sessionID
        exchange = MeshExchange(localFrameID: sessionID)
        exchange.setPublishedFrame(sessionID, isReference: false, frameFromLocal: matrix_identity_float4x4)
        exchange.onFullSyncRequest = { [weak self] peer in self?.sendFullSync(to: .peer(peer)) }
        exchange.onRemoteFrameChanged = { [weak self] peer, _, hadMesh in
            guard hadMesh, let self else { return }
            // 相手のワールド座標が変わった。前の推定値は使えない
            self.resetAlignment(with: peer)
            self.onPeerSessionChanged?(peer)
        }
    }

    // MARK: - 継続的な処理

    /// 自端末のメッシュの変化を一定間隔で配る
    public func startPublishing() {
        publishTask?.cancel()
        publishTask = Task { [weak self] in
            while !Task.isCancelled {
                guard let interval = self?.configuration.publishInterval else { return }
                try? await Task.sleep(for: interval)
                self?.flushOutgoing()
            }
        }
    }

    /// 受け取ったメッシュで、相手ごとの変換を一定間隔で補正する
    public func startRefinement() {
        refinementTask?.cancel()
        refinementTask = Task { [weak self] in
            while !Task.isCancelled {
                guard let interval = self?.configuration.refinementInterval else { return }
                try? await Task.sleep(for: interval)
                await self?.refineNextPeer()
            }
        }
    }

    /// 配信と補正の両方を始める
    public func start() {
        startPublishing()
        startRefinement()
    }

    public func stopPublishing() {
        publishTask?.cancel()
        publishTask = nil
    }

    public func stopRefinement() {
        refinementTask?.cancel()
        refinementTask = nil
    }

    public func stop() {
        stopPublishing()
        stopRefinement()
    }

    // MARK: - 自端末のメッシュ

    /// 自端末の ARKit セッションを（再）開始した。ワールド座標が変わるので、メッシュとすべての推定値を捨てる。
    ///
    /// 相手の端末には新しいワールド座標として届き、相手側でも自端末との推定値がリセットされる。
    public func beginLocalSession() {
        localSessionID = UUID()
        exchange.resetLocalMap(frameID: localSessionID)
        exchange.setPublishedFrame(localSessionID, isReference: false, frameFromLocal: matrix_identity_float4x4)
        for peer in Array(alignments.keys) { resetAlignment(with: peer) }
    }

    public func updateLocalMesh(_ patch: MeshPatch) {
        exchange.updateLocalMesh(patch)
    }

    public func removeLocalMesh(id: UUID) {
        exchange.removeLocalMesh(id: id)
    }

    // MARK: - 送受信

    /// 溜まっている変化をすぐに全員に送る（`startPublishing()` していれば一定間隔で自動的に呼ばれる）
    public func flushOutgoing() {
        exchange.flush()
    }

    /// 自端末のメッシュをすべて送る（任意のタイミングでの共有や、途中参加した端末向け）
    public func sendFullSync(to destination: MeshSyncDestination = .broadcast) {
        exchange.sendFullSync(to: destination)
    }

    /// 相手にメッシュをすべて送るよう頼む
    public func requestFullSync(from peer: String) {
        exchange.requestFullSync(from: peer)
    }

    /// 送受信の処理待ちがなくなるまで待つ
    public func waitForPendingMessages() async {
        await exchange.waitForPendingMessages()
    }

    /// 受け取ったバイト列を処理する。デコードはメインスレッドの外で行い、届いた順に反映する
    public func receive(_ data: Data, from peer: String) {
        exchange.receive(data, from: peer)
    }

    /// 受け取ったメッセージを処理する（復号を自分で済ませた場合）
    public func receive(_ message: MeshSyncMessage, from peer: String) {
        exchange.receive(message, from: peer)
    }

    /// 端末が抜けた（アプリが切断を検知したときに呼ぶ）。
    ///
    /// - Parameter keepsAlignment: `true` なら推定値と表示用の変換を残す（抜けた人が置いたコンテンツを、最後の位置に表示し続ける）
    public func removePeer(_ peer: String, keepsAlignment: Bool = true) {
        exchange.removePeer(peer)
        if !keepsAlignment { forget(peer) }
    }

    // MARK: - 位置合わせ

    /// 今すぐ `peer` と位置合わせする（任意のタイミングでの変換行列の作成）。
    ///
    /// 品質の基準を満たせば、推定値との差が大きくても確認を待たずに採用する。
    /// 相手のメッシュをまだ持っていなければ全量同期を頼んで `nil` を返す（届いたあとにもう一度呼ぶ）。
    ///
    /// - Parameters:
    ///   - initialGuess: 既知の近似値（相手の座標 → 自端末の座標）。省略すると現在の推定値、それもなければ大域探索
    ///   - forcesGlobalSearch: 現在の推定値を無視して大域探索する
    @discardableResult
    public func align(
        with peer: String, initialGuess: simd_float4x4? = nil, forcesGlobalSearch: Bool = false
    ) async -> AlignmentDecision? {
        let guess = forcesGlobalSearch ? nil : (initialGuess?.rigidInverse ?? states[peer]?.filter.estimate)
        return await performAlignment(
            with: peer, initialGuess: guess, skipsConfirmation: true, restrictsToPivot: false, priority: .userInitiated)
    }

    /// 受け取ったメッシュを持つすべての相手と、順に 1 回ずつ補正する（継続的な補正を自分で回すとき用）
    public func refineAll() async {
        for peer in remoteMaps.keys.sorted() { await refine(with: peer) }
    }

    /// `peer` との推定値を捨てて未位置合わせの状態に戻す
    public func resetAlignment(with peer: String) {
        states[peer] = PeerState(epoch: nextEpoch)
        nextEpoch += 1
        if alignments[peer] != nil { alignments[peer] = PeerAlignment() }
        presentation.setTarget(nil, for: peer)
    }

    private func forget(_ peer: String) {
        states.removeValue(forKey: peer)
        alignments.removeValue(forKey: peer)
        presentation.setTarget(nil, for: peer)
    }

    /// 継続的な補正の 1 回分。最も長く合わせていない相手を 1 台だけ合わせる（CPU の使用を平らにする）
    private func refineNextPeer() async {
        let candidates = remoteMaps.keys.filter { needsRefinement($0) }
        let next = candidates.min { a, b in
            (states[a]?.lastAlignment?.time ?? .now - .seconds(3600)) < (states[b]?.lastAlignment?.time ?? .now - .seconds(3600))
        }
        if let next { await refine(with: next) }
    }

    private func needsRefinement(_ peer: String) -> Bool {
        guard let remote = remoteMaps[peer], !remote.isEmpty else { return false }
        guard let state = states[peer], state.filter.estimate != nil, let last = state.lastAlignment else { return true }
        return last.local != localMap.revision || last.remote != remote.revision
            || ContinuousClock.now - last.time >= configuration.maximumRefinementInterval
    }

    @discardableResult
    private func refine(with peer: String) async -> AlignmentDecision? {
        let state = states[peer] ?? PeerState()
        let relocalize = state.filter.estimate == nil || state.consecutiveFailures >= configuration.relocalizeAfterFailures
        return await performAlignment(
            with: peer,
            initialGuess: relocalize ? nil : state.filter.estimate,
            skipsConfirmation: false,
            restrictsToPivot: !relocalize,
            priority: configuration.refinementPriority
        )
    }

    /// - Parameter initialGuess: 相手の座標 ← 自端末の座標
    private func performAlignment(
        with peer: String, initialGuess: simd_float4x4?, skipsConfirmation: Bool, restrictsToPivot: Bool, priority: TaskPriority
    ) async -> AlignmentDecision? {
        var state = states[peer] ?? PeerState()
        guard !state.isAligning else { return nil }
        var alignment = alignments[peer] ?? PeerAlignment()
        guard let remote = remoteMaps[peer], !remote.isEmpty, !localMap.isEmpty else {
            if remoteMaps[peer]?.isEmpty ?? true { exchange.requestFullSyncIfNeeded(from: peer) }
            if state.filter.estimate == nil { alignment.status = .waitingForMesh }
            alignments[peer] = alignment
            return nil
        }
        state.isAligning = true
        states[peer] = state
        if state.filter.estimate == nil {
            alignment.status = .searching
            alignments[peer] = alignment
        }
        defer { states[peer]?.isAligning = false }

        let local = localMap
        let registration = configuration.registration
        let radius = restrictsToPivot ? configuration.refinementRadius : nil
        let center = radius == nil ? nil : (presentation.pivot ?? presentation.defaultPivot)
        let revisions = (local: local.revision, remote: remote.revision)
        let epoch = state.epoch

        let (result, probes) = await Task.detached(priority: priority) {
            let localCloud = local.pointCloud(voxelSize: registration.sourceVoxelSize, center: center, radius: radius ?? .infinity)
            let remoteCloud = remote.pointCloud(voxelSize: registration.targetVoxelSize)
            let result = SceneRegistration.align(
                local: localCloud, reference: remoteCloud, initialGuess: initialGuess, configuration: registration)
            return (result, localCloud.probePoints)
        }.value

        // 待っている間に、リセットされたり、どちらかのワールド座標が変わったり、相手が取り除かれたりしたら捨てる
        guard var current = states[peer], current.epoch == epoch, remoteMaps[peer]?.frameID == remote.frameID,
            localMap.frameID == local.frameID
        else { return nil }
        alignment = alignments[peer] ?? PeerAlignment()

        current.lastAlignment = (revisions.local, revisions.remote, .now)
        if radius == nil, let center = probes.first { presentation.setDefaultPivot(center) }
        alignment.lastResult = result
        guard let result else {
            registerFailure(&current, &alignment)
            states[peer] = current
            alignments[peer] = alignment
            return nil
        }
        let decision = current.filter.consider(
            result, probes: probes, policy: configuration.acceptance, skipsConfirmation: skipsConfirmation)
        alignment.lastDecision = decision
        switch decision {
        case .initialized, .fused, .relocalized:
            current.consecutiveFailures = 0
            alignment.status = .tracking
            alignment.estimatedLocalFromPeer = current.filter.estimate?.rigidInverse
            // 初回は即座に合わせる。以後は表示側がゆっくり追従する
            presentation.setTarget(current.filter.estimate, for: peer, snaps: decision == .initialized)
        case .awaitingConfirmation:
            break
        case .rejected:
            registerFailure(&current, &alignment)
        }
        states[peer] = current
        alignments[peer] = alignment
        return decision
    }

    private func registerFailure(_ state: inout PeerState, _ alignment: inout PeerAlignment) {
        state.consecutiveFailures += 1
        if state.filter.estimate == nil {
            alignment.status = .searching
        } else if state.consecutiveFailures >= 2 {
            alignment.status = .degraded
        }
    }

    // MARK: - 座標変換

    /// 表示用の変換を 1 フレーム進める（メインスレッドから呼ぶ場合の簡易版。描画スレッドからは `presentation.advance(deltaTime:)`）
    public func advancePresentation(deltaTime: TimeInterval) {
        presentation.advance(deltaTime: deltaTime)
    }

    /// 相手の端末の座標 → 自端末の座標。未推定なら `nil`
    public func localFromPeer(_ peer: String, using source: TransformSource = .presented) -> simd_float4x4? {
        switch source {
        case .presented: presentation.localFromPeer(peer)
        case .estimated: alignments[peer]?.estimatedLocalFromPeer
        }
    }

    /// 相手の端末の座標で表した姿勢を、自端末の座標へ変換する
    public func convert(_ transform: simd_float4x4, fromPeer peer: String, using source: TransformSource = .presented) -> simd_float4x4? {
        localFromPeer(peer, using: source).map { $0 * transform }
    }

    /// 自端末の座標で表した姿勢を、相手の端末の座標へ変換する
    public func convert(_ transform: simd_float4x4, toPeer peer: String, using source: TransformSource = .presented) -> simd_float4x4? {
        localFromPeer(peer, using: source).map { $0.rigidInverse * transform }
    }

    public func convert(point: SIMD3<Float>, fromPeer peer: String, using source: TransformSource = .presented) -> SIMD3<Float>? {
        localFromPeer(peer, using: source).map { $0.transformPoint(point) }
    }

    public func convert(point: SIMD3<Float>, toPeer peer: String, using source: TransformSource = .presented) -> SIMD3<Float>? {
        localFromPeer(peer, using: source).map { $0.rigidInverse.transformPoint(point) }
    }
}
