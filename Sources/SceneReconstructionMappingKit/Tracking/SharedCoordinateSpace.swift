//
//  SharedCoordinateSpace.swift
//  SceneReconstructionMappingKit
//

import Foundation
import Observation
import simd

/// 空間メッシュを使って、複数端末のワールド座標を 1 つの共有座標にそろえる。
///
/// 各端末のワールド座標は独立したまま変えない。共有座標は最初のホストのワールド座標で、
/// 各端末は「自端末 → 共有座標」の変換 (`referenceFromLocal`) を持つ。
///
/// - 基準端末 (`.reference`): 自分のメッシュを共有座標に直して配信する。最初のホストでは変換は単位行列
/// - 追従端末 (`.follower`): 基準端末のメッシュを受け取り、自分のメッシュと重ねて `referenceFromLocal` を推定する。
///   自分のメッシュは配信しない
///
/// ホストが抜けたら、位置合わせ済みの端末が `promoteToReference()` で引き継ぎ、
/// 残りの端末は `followReference(_:)` で参照先を切り替える。共有座標は変わらないので、コンテンツは動かない。
///
/// 共有するコンテンツは共有座標で表し、`presentation`（どのスレッドからでも使える）の `localFromReference` を
/// 共有コンテンツの親（RealityKit なら `SceneReconstructionMappingKitRealityKit` の `SharedSpaceRootComponent`、
/// 自前の描画ならモデル行列）に掛けて表示する。
/// 推定値が更新されても、表示用の変換はゆっくり追従するので、コンテンツが急に動かない。
///
/// 重い処理（位置合わせ、メッセージのエンコード・デコード）はメインスレッドの外で行う。
/// 端末の発見・接続・離脱の検出はアプリが行う。端末はアプリが `receive(_:from:)` に渡す名前で区別する。
@MainActor
@Observable
public final class SharedCoordinateSpace {
    public enum Role: Sendable, Equatable {
        case reference
        case follower(referencePeer: String)
    }

    public enum Status: Sendable, Equatable {
        case idle
        /// 位置合わせに必要なメッシュが揃っていない
        case waitingForMesh
        /// 初回の位置合わせ（大域探索）中
        case searching
        /// 位置合わせ済み。継続的に補正している（基準端末では常にこの状態）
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

    public struct Configuration: Sendable {
        public var registration = RegistrationConfiguration()
        public var acceptance = AlignmentAcceptancePolicy()
        public var smoothing = TransformSmoother.Configuration()
        /// 自端末のメッシュの変化を配信する間隔（基準端末のみ）
        public var publishInterval: Duration = .seconds(1)
        /// 継続的な補正の間隔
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

    /// 役割。直接書き換えると位置合わせはやり直しになる（共有座標を保ったまま切り替えるには
    /// `promoteToReference()` / `followReference(_:)` を使う）
    public var role: Role {
        didSet {
            guard role != oldValue, !isChangingRoleInternally else { return }
            resetAlignment()
            applyDefaultFrame()
        }
    }
    public var configuration: Configuration {
        didSet { presentation.setConfiguration(configuration.smoothing) }
    }
    public private(set) var status: Status = .idle
    public var localMap: SpatialMeshMap { exchange.localMap }
    public var remoteMaps: [String: SpatialMeshMap] { exchange.remoteMaps }
    /// 共有座標の識別子。基準端末では常にあり、追従端末では位置合わせが済むと決まる
    public private(set) var sharedFrameID: UUID?
    /// 直近の位置合わせの結果（棄却されたものも含む）
    public private(set) var lastResult: AlignmentResult?
    /// 直近の採否
    public private(set) var lastDecision: AlignmentDecision?

    /// 表示用の変換。どのスレッドからでも使える（Metal の描画スレッドなど）
    @ObservationIgnored public let presentation: SharedSpacePresentation

    /// 推定値（自端末 → 共有座標）。未推定なら `nil`
    public var estimatedReferenceFromLocal: simd_float4x4? {
        role == .reference ? referenceAnchor : filter.estimate
    }

    public var isAligned: Bool { estimatedReferenceFromLocal != nil }

    /// 画面に出している変換（自端末 → 共有座標）。毎フレーム変わるので Observation の対象ではない
    public var presentedReferenceFromLocal: simd_float4x4 { presentation.current.referenceFromLocal }

    /// 画面に出している変換（共有座標 → 自端末）。共有コンテンツの親に適用する
    public var presentedLocalFromReference: simd_float4x4 { presentation.current.localFromReference }

    /// 表示用の変換が目標へ移動中
    public var isPresentationSettling: Bool { presentation.current.isSettling }

    /// 動きを測る注目点（自端末座標）。`nil` ならローカルマップの中心。デバイスの位置を入れると、ユーザーの周りほど正確に追従する。
    /// 描画スレッドから設定するときは `presentation.pivot` を使う
    public var presentationPivot: SIMD3<Float>? {
        get { presentation.pivot }
        set { presentation.pivot = newValue }
    }

    /// 送信・受信の処理待ちのメッセージがある
    public var hasPendingMessages: Bool { exchange.hasPendingMessages }

    // MARK: コールバック

    /// メッセージの送信。アプリの通信路（MultipeerConnectivity など）で `destination` に送る。
    /// エンコードはメインスレッドの外で済ませてから、メインスレッドで呼ばれる
    public var send: (@MainActor (Data, MeshSyncDestination) -> Void)? {
        get { exchange.send }
        set { exchange.send = newValue }
    }
    /// 参照している基準端末の共有座標が別のものに変わった（ホストが ARKit セッションを開き直したなど）。
    /// 推定値はリセットされ、古い共有座標で置いたコンテンツの位置は意味を持たなくなる
    @ObservationIgnored public var onReferenceSessionChanged: (@MainActor () -> Void)?
    /// 受け取ったデータを復号できなかった（データと送り手の名前）
    public var onReceiveError: (@MainActor (any Error, String) -> Void)? {
        get { exchange.onReceiveError }
        set { exchange.onReceiveError = newValue }
    }

    // MARK: 内部状態

    @ObservationIgnored private let exchange: MeshExchange
    @ObservationIgnored private var filter = AlignmentFilter()
    @ObservationIgnored private var publishTask: Task<Void, Never>?
    @ObservationIgnored private var refinementTask: Task<Void, Never>?
    @ObservationIgnored private var isAligning = false
    @ObservationIgnored private var isChangingRoleInternally = false
    @ObservationIgnored private var consecutiveFailures = 0
    @ObservationIgnored private var lastAlignment: (local: UInt64, remote: UInt64, time: ContinuousClock.Instant)?
    /// 取りこぼしで全量同期を頼み直す最短の間隔（テストで変える）
    var fullSyncRequestInterval: Duration {
        get { exchange.fullSyncRequestInterval }
        set { exchange.fullSyncRequestInterval = newValue }
    }
    /// 自端末の ARKit セッション（ワールド座標）の識別子
    @ObservationIgnored private var localSessionID = UUID()
    /// 基準端末のときの「自端末 → 共有座標」。最初のホストは単位行列、引き継いだ端末は引き継いだ時点の推定値
    @ObservationIgnored private var referenceAnchor = matrix_identity_float4x4

    public init(role: Role, configuration: Configuration = .init()) {
        self.role = role
        self.configuration = configuration
        presentation = SharedSpacePresentation(configuration: configuration.smoothing)
        exchange = MeshExchange(localFrameID: localSessionID)
        exchange.onFullSyncRequest = { [weak self] peer in self?.sendFullSync(to: .peer(peer)) }
        exchange.onRemoteFrameChanged = { [weak self] peer, message, hadMesh in
            self?.remoteFrameChanged(peer: peer, message: message, hadMesh: hadMesh)
        }
        applyDefaultFrame()
    }

    /// 役割の既定の座標系。最初のホストは自端末のワールド座標が共有座標になる
    private func applyDefaultFrame() {
        switch role {
        case .reference:
            referenceAnchor = matrix_identity_float4x4
            sharedFrameID = localSessionID
            exchange.setPublishedFrame(localSessionID, isReference: true, frameFromLocal: matrix_identity_float4x4)
            presentation.setTarget(matrix_identity_float4x4, snaps: true)
            status = .tracking
        case .follower:
            sharedFrameID = nil
            exchange.setPublishedFrame(localSessionID, isReference: false, frameFromLocal: matrix_identity_float4x4)
        }
    }

    // MARK: - 開始・停止

    /// （基準端末なら）自端末のメッシュの配信と、（追従端末なら）継続的な補正を始める
    public func start() {
        stop()
        publishTask = Task { [weak self] in
            while !Task.isCancelled {
                guard let interval = self?.configuration.publishInterval else { return }
                try? await Task.sleep(for: interval)
                self?.flushOutgoing()
            }
        }
        refinementTask = Task { [weak self] in
            while !Task.isCancelled {
                guard let interval = self?.configuration.refinementInterval else { return }
                try? await Task.sleep(for: interval)
                await self?.continuousRefinementStep()
            }
        }
    }

    public func stop() {
        publishTask?.cancel()
        refinementTask?.cancel()
        publishTask = nil
        refinementTask = nil
    }

    // MARK: - ホストの引き継ぎ

    /// 共有座標を保ったまま、この端末が基準端末（ホスト）になる。
    ///
    /// 位置合わせ済みの追従端末でだけ成功する。現在の推定値を固定し、以後は自分のメッシュを共有座標に直して配信する。
    /// 共有座標は変わらないので、どの端末でもコンテンツは動かない。
    /// - Returns: 位置合わせが済んでおらず引き継げないときは `false`
    @discardableResult
    public func promoteToReference() -> Bool {
        guard case .follower = role, let estimate = filter.estimate, let frame = sharedFrameID else { return false }
        isChangingRoleInternally = true
        role = .reference
        isChangingRoleInternally = false
        referenceAnchor = estimate
        exchange.setPublishedFrame(frame, isReference: true, frameFromLocal: estimate)
        presentation.setTarget(estimate)
        consecutiveFailures = 0
        status = .tracking
        sendFullSync()
        return true
    }

    /// 共有座標を保ったまま、参照する基準端末を `peer` に切り替える（ホストが抜けて別の端末が引き継いだとき）。
    ///
    /// 推定値はそのまま使い続け、新しい基準端末から共有座標のメッシュが届いたら補正を再開する。
    /// まだどの共有座標にも合わせていない場合は、`role` を設定したのと同じ（初めから位置合わせする）。
    public func followReference(_ peer: String) {
        guard role != .follower(referencePeer: peer) else { return }
        guard sharedFrameID != nil, let current = estimatedReferenceFromLocal else {
            role = .follower(referencePeer: peer)
            return
        }
        isChangingRoleInternally = true
        role = .follower(referencePeer: peer)
        isChangingRoleInternally = false
        filter.seed(current)
        presentation.setTarget(current)
        exchange.setPublishedFrame(localSessionID, isReference: false, frameFromLocal: matrix_identity_float4x4)
        consecutiveFailures = 0
        lastAlignment = nil
        if referenceMap(of: peer) == nil { requestFullSync(from: peer) }
    }

    // MARK: - 自端末のメッシュ

    /// 自端末の ARKit セッションを（再）開始した。ワールド座標が変わるので、メッシュと推定値を捨てる。
    ///
    /// 基準端末が呼ぶと共有座標そのものが新しくなり、追従端末はすべて位置合わせをやり直す。
    public func beginLocalSession() {
        localSessionID = UUID()
        exchange.resetLocalMap(frameID: localSessionID)
        if role != .reference { resetAlignment() }
        applyDefaultFrame()
    }

    public func updateLocalMesh(_ patch: MeshPatch) {
        exchange.updateLocalMesh(patch)
    }

    public func removeLocalMesh(id: UUID) {
        exchange.removeLocalMesh(id: id)
    }

    // MARK: - 送信

    /// 溜まっている変化をすぐに送る（基準端末のみ。`start()` していれば一定間隔で自動的に呼ばれる）
    public func flushOutgoing() {
        guard role == .reference else { return }
        exchange.flush()
    }

    /// 自端末のメッシュをすべて送る（基準端末のみ。任意のタイミングでの共有や、途中参加した端末向け）
    public func sendFullSync(to destination: MeshSyncDestination = .broadcast) {
        guard role == .reference else { return }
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

    // MARK: - 受信

    /// 受け取ったバイト列を処理する。デコードはメインスレッドの外で行い、届いた順に反映する
    public func receive(_ data: Data, from peer: String) {
        exchange.receive(data, from: peer)
    }

    /// 受け取ったメッセージを処理する（復号を自分で済ませた場合）
    public func receive(_ message: MeshSyncMessage, from peer: String) {
        exchange.receive(message, from: peer)
    }

    private func remoteFrameChanged(peer: String, message: MeshSyncMessage, hadMesh: Bool) {
        // 参照先が「今の共有座標とは別の共有座標」を配り始めた = 共有座標そのものが変わった
        if hadMesh, message.isReferenceFrame, role == .follower(referencePeer: peer),
            let shared = sharedFrameID, message.frameID != shared
        {
            resetAlignment()
            onReferenceSessionChanged?()
        }
    }

    private func requestFullSyncIfNeeded(from peer: String) {
        exchange.requestFullSyncIfNeeded(from: peer)
    }

    /// 端末が抜けた（アプリが切断を検知したときに呼ぶ）。
    ///
    /// 参照中の基準端末が抜けても推定値は残るので、コンテンツはその場に留まる。
    /// 補正と途中参加を続けるには、残った端末のどれかで `promoteToReference()` を呼ぶ。
    public func removePeer(_ peer: String) {
        exchange.removePeer(peer)
    }

    // MARK: - 位置合わせ

    /// 今すぐ位置合わせする（任意のタイミングでの変換行列の作成）。
    ///
    /// 品質の基準を満たせば、推定値との差が大きくても確認を待たずに採用する。
    /// 参照先のメッシュをまだ持っていなければ全量同期を頼んで `nil` を返す（届いたあとにもう一度呼ぶ）。
    ///
    /// - Parameters:
    ///   - initialGuess: 既知の近似値（手で合わせた行列など）。省略すると現在の推定値、それもなければ大域探索
    ///   - forcesGlobalSearch: 現在の推定値を無視して大域探索する
    @discardableResult
    public func alignNow(initialGuess: simd_float4x4? = nil, forcesGlobalSearch: Bool = false) async -> AlignmentDecision? {
        let guess = forcesGlobalSearch ? nil : (initialGuess ?? filter.estimate)
        return await performAlignment(
            initialGuess: guess, skipsConfirmation: true, restrictsToPivot: false, priority: .userInitiated)
    }

    /// 追従端末の推定値を捨てて未位置合わせの状態に戻す（基準端末では何もしない）
    public func resetAlignment() {
        guard role != .reference else { return }
        filter.reset()
        presentation.setTarget(nil)
        sharedFrameID = nil
        consecutiveFailures = 0
        lastAlignment = nil
        lastResult = nil
        lastDecision = nil
        status = .idle
    }

    /// 位置合わせに使える、参照先の共有座標のメッシュ
    private func referenceMap(of peer: String) -> SpatialMeshMap? {
        guard let map = remoteMaps[peer], map.isReferenceFrame, !map.isEmpty else { return nil }
        if let sharedFrameID, map.frameID != sharedFrameID { return nil }
        return map
    }

    private func continuousRefinementStep() async {
        guard case .follower(let peer) = role else { return }
        guard let remote = referenceMap(of: peer) else {
            requestFullSyncIfNeeded(from: peer)
            return
        }
        let hasEstimate = filter.estimate != nil
        if hasEstimate, let last = lastAlignment, last.local == localMap.revision, last.remote == remote.revision,
            ContinuousClock.now - last.time < configuration.maximumRefinementInterval
        {
            return
        }
        let relocalize = !hasEstimate || consecutiveFailures >= configuration.relocalizeAfterFailures
        await performAlignment(
            initialGuess: relocalize ? nil : filter.estimate,
            skipsConfirmation: false,
            restrictsToPivot: !relocalize,
            priority: configuration.refinementPriority
        )
    }

    @discardableResult
    private func performAlignment(
        initialGuess: simd_float4x4?, skipsConfirmation: Bool, restrictsToPivot: Bool, priority: TaskPriority
    ) async -> AlignmentDecision? {
        guard case .follower(let peer) = role, !isAligning else { return nil }
        guard let remote = referenceMap(of: peer), !localMap.isEmpty else {
            // 途中参加などで参照先のメッシュをまだ持っていない（届けば次の機会に合わせる）
            if referenceMap(of: peer) == nil { requestFullSyncIfNeeded(from: peer) }
            if filter.estimate == nil { status = .waitingForMesh }
            return nil
        }
        isAligning = true
        defer { isAligning = false }
        if filter.estimate == nil { status = .searching }

        let local = localMap
        let registration = configuration.registration
        let radius = restrictsToPivot ? configuration.refinementRadius : nil
        let center = radius == nil ? nil : (presentation.pivot ?? presentation.defaultPivot)
        let revisions = (local: local.revision, remote: remote.revision)

        let (result, probes) = await Task.detached(priority: priority) {
            let localCloud = local.pointCloud(voxelSize: registration.sourceVoxelSize, center: center, radius: radius ?? .infinity)
            let remoteCloud = remote.pointCloud(voxelSize: registration.targetVoxelSize)
            let result = SceneRegistration.align(
                local: localCloud, reference: remoteCloud, initialGuess: initialGuess, configuration: registration)
            return (result, localCloud.probePoints)
        }.value

        // 待っている間に役割や座標系が変わっていたら捨てる
        guard role == .follower(referencePeer: peer), remoteMaps[peer]?.frameID == remote.frameID,
            localMap.frameID == local.frameID
        else { return nil }

        lastAlignment = (revisions.local, revisions.remote, .now)
        if radius == nil, let center = probes.first { presentation.setDefaultPivot(center) }
        lastResult = result
        guard let result else {
            registerFailure()
            return nil
        }
        let decision = filter.consider(
            result, probes: probes, policy: configuration.acceptance, skipsConfirmation: skipsConfirmation)
        lastDecision = decision
        switch decision {
        case .initialized, .fused, .relocalized:
            consecutiveFailures = 0
            status = .tracking
            if sharedFrameID == nil { sharedFrameID = remote.frameID }
            // 初回はゆっくり動かす意味がないので即座に合わせる。以後は表示側がゆっくり追従する
            presentation.setTarget(filter.estimate, snaps: decision == .initialized)
        case .awaitingConfirmation:
            break
        case .rejected:
            registerFailure()
        }
        return decision
    }

    private func registerFailure() {
        consecutiveFailures += 1
        if filter.estimate == nil {
            status = .searching
        } else if consecutiveFailures >= 2 {
            status = .degraded
        }
    }

    // MARK: - 表示

    /// 表示用の変換を 1 フレーム進める（メインスレッドから呼ぶ場合の簡易版。描画スレッドからは `presentation.advance(deltaTime:)`）
    public func advancePresentation(deltaTime: TimeInterval) {
        presentation.advance(deltaTime: deltaTime)
    }

    // MARK: - 座標変換

    /// 自端末 → 共有座標の変換。未推定なら `nil`
    public func referenceFromLocal(_ source: TransformSource = .presented) -> simd_float4x4? {
        guard isAligned else { return nil }
        switch source {
        case .presented: return presentedReferenceFromLocal
        case .estimated: return estimatedReferenceFromLocal
        }
    }

    /// 自端末ワールド座標の姿勢を共有座標へ変換する
    ///
    /// 既定では表示中の変換を使うので、ユーザーが手で置いた場所と見た目が一致する。
    public func convertToReference(_ localTransform: simd_float4x4, using source: TransformSource = .presented) -> simd_float4x4? {
        referenceFromLocal(source).map { $0 * localTransform }
    }

    /// 共有座標の姿勢を自端末ワールド座標へ変換する
    public func convertToLocal(_ referenceTransform: simd_float4x4, using source: TransformSource = .presented) -> simd_float4x4? {
        referenceFromLocal(source).map { $0.rigidInverse * referenceTransform }
    }

    public func convertToReference(point: SIMD3<Float>, using source: TransformSource = .presented) -> SIMD3<Float>? {
        referenceFromLocal(source).map { $0.transformPoint(point) }
    }

    public func convertToLocal(point: SIMD3<Float>, using source: TransformSource = .presented) -> SIMD3<Float>? {
        referenceFromLocal(source).map { $0.rigidInverse.transformPoint(point) }
    }
}
