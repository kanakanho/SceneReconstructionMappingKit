# SceneReconstructionMappingKit

`SceneReconstructionProvider` が作る空間メッシュを端末間で共有し、**各端末のワールド座標を 1 つの共有座標にそろえる**ための Swift パッケージです。

- 任意のタイミングでメッシュを送り、**変換行列（`referenceFromLocal`）を作れます**
- 継続的にメッシュを同期・再推定して**ずれを減らします**。更新のたびにコンテンツが飛ばないよう、採否の判定と表示用の平滑化を入れています
- 通信路は問いません（MultipeerConnectivity / ImmersiveRPCKit / GroupActivities など）

## 2 つのインターフェイス

| クラス | 座標の考え方 | 向いている用途 |
| --- | --- | --- |
| `SharedCoordinateSpace` | 全員がホストのワールド座標（共有座標）に従う。ホストだけがメッシュを配る | すべてが仮想のオブジェクトで、全員の画面で位置と向きがそろえばよい場合 |
| `PeerCoordinateSolver` | 共有座標もホストもない。全員がメッシュを配り、相手ごとに「相手の座標 → 自端末の座標」を推定する | 現実空間に置くコンテンツ。置いた人の座標で持てば、置いた本人の画面では補正で動かない |

どちらも位置合わせ・採否の判定・平滑化・メッシュの同期は共通です。使い方は [端末間の変換（PeerCoordinateSolver）](#端末間の変換peercoordinatesolver) を参照してください。

| 項目     | バージョン |
| -------- | ---------- |
| visionOS | 26.0+      |
| Swift    | 6.2+       |

位置合わせのロジックは macOS でも動くので、`swift test` で検証できます。

## モジュール構成

| プロダクト | 内容 | 依存 |
| --- | --- | --- |
| `SceneReconstructionMappingKit` | 位置合わせ・メッシュ同期・座標変換・平滑化、`SceneMeshCapture`（visionOS のみ） | Foundation / simd / ARKit。**RealityKit には依存しない** |
| `SceneReconstructionMappingKitRealityKit` | `SharedSpaceRootComponent` / `SharedSpaceRootSystem`（共有コンテンツの親に変換を毎フレーム適用）、`PeerSpaceRootComponent` / `PeerSpaceRootSystem`（相手が置いたコンテンツの親に、相手との変換を毎フレーム適用） | 上記 + RealityKit |

Metal / CompositorServices など RealityKit を使わない描画では、`SceneReconstructionMappingKit` だけを依存に加えます（[RealityKit を使わない場合](#realitykit-を使わない場合) を参照）。

```swift
dependencies: [
    .package(path: "../SceneReconstructionMappingKit"),
],
targets: [
    .target(
        name: "YourApp",
        dependencies: [
            .product(name: "SceneReconstructionMappingKit", package: "SceneReconstructionMappingKit"),
            // RealityKit を使う場合のみ
            .product(name: "SceneReconstructionMappingKitRealityKit", package: "SceneReconstructionMappingKit"),
        ]
    ),
]
```

---

## 考え方

```
基準端末 (reference)                       追従端末 (follower)
 SceneReconstructionProvider                 SceneReconstructionProvider
        │ MeshAnchor                                 │ MeshAnchor
        ▼                                            ▼
 MeshPatch（5cm ボクセルで間引いた点+法線）   MeshPatch
        │                                            │
        └──── MeshSyncMessage（差分 / 全量）────▶ remoteMaps["host"]
                                                     │
                                  大域探索 + ICP（4 自由度: ヨー角 + 並進）
                                                     ▼
                                 AlignmentFilter（品質判定・飛びの確認・平滑化）
                                                     ▼
                                 TransformSmoother（表示用の変換をゆっくり追従）
                                                     ▼
                                 SharedSpaceRootComponent（共有コンテンツの親）
```

- 各端末のワールド座標は独立したまま変えません。**共有座標 = 最初のホストのワールド座標**で、各端末は「自端末 → 共有座標」の変換を持ちます
- 基準端末（ホスト）は補正しないので、基準端末のコンテンツは決して動きません
- 追従端末は「基準端末のメッシュ」に「自分のメッシュ」を重ねて `referenceFromLocal` を推定します
- visionOS のワールド座標は Y 軸が重力方向にそろっているので、既定では **ヨー角 + 並進の 4 自由度**だけを推定します（6 自由度より頑健で速い）

### 初回（初期値なし）の位置合わせ

1. 壁の法線方向のヒストグラムを相互相関してヨー角の候補を出す
2. 床・机・天井の高さのヒストグラムを相互相関して高さの差を出す
3. 壁の点を水平格子に落とし、同じ向きの壁のセル同士で水平並進を投票する
4. 候補を ICP で詰め、**「一致する点 − 矛盾する点 × 5」**で順位をつける
   - 矛盾 = 相手のメッシュのすぐ近く（相手が観測済みの場所）に写るのに対応する面がない点
   - 相手がまだ観測していない場所に写る点は数えないので、部分的な重なりでも不利になりません
   - 対称な部屋での 180° の取り違えは「重なりは広いが食い違う」ので、これで避けられます
5. 次点の候補との差から `confidence` を出し、低ければ `isAmbiguous` にします

### 継続的な補正でコンテンツを飛ばさない工夫

| 層 | 役割 |
| --- | --- |
| ICP（前回の推定値から） | 床しか見えないなど拘束の弱い方向は更新しない（固有値で判定） |
| `AlignmentFilter` | fitness / RMSE / 対応点数が基準未満なら捨てる。小さな補正は指数平滑で混ぜる。**15cm または 5° を超える補正は、同じ答えが 3 回続くまで採用しない** |
| `TransformSmoother` | 表示用の変換を目標へ **8cm/s・4°/s 以下**でゆっくり動かす。4mm 未満の補正は反映しない（微振動を防ぐ）。1m 以上の差は即座に切り替える |

ずれは「ユーザーの周り（`presentationPivot`）のコンテンツがどれだけ動くか」で測ります。原点まわりの回転でも、遠くのコンテンツが弧を描いて動かないよう、注目点を中心に補間します。

---

## 使い方

### 1. アプリ全体のモデル

```swift
import ARKit
import SceneReconstructionMappingKit
import SceneReconstructionMappingKitRealityKit  // RealityKit を使う場合

@MainActor
@Observable
final class AppModel {
    let session = ARKitSession()
    let worldTracking = WorldTrackingProvider()
    let capture = SceneMeshCapture()          // SceneReconstructionProvider をラップ
    let space: SharedCoordinateSpace

    init(isHost: Bool) {
        space = SharedCoordinateSpace(role: isHost ? .reference : .follower(referencePeer: "host"))
        SharedSpaceRootSystem.registerTypes()  // RealityKit を使う場合
    }
}
```

`referencePeer` は、`receive(_:from:)` に渡す送り手の名前（`MCPeerID.displayName` など）と同じにします。

### 2. 通信路をつなぐ（MultipeerConnectivity の例）

```swift
space.send = { data, destination in
    switch destination {
    case .broadcast:
        try? mcSession.send(data, toPeers: mcSession.connectedPeers, with: .reliable)
    case .peer(let name):
        let peers = mcSession.connectedPeers.filter { $0.displayName == name }
        try? mcSession.send(data, toPeers: peers, with: .reliable)
    }
}

// MCSessionDelegate
nonisolated func session(_ session: MCSession, didReceive data: Data, fromPeer peerID: MCPeerID) {
    Task { @MainActor in space.receive(data, from: peerID.displayName) }  // デコードは内部でメインスレッド外
}
```

ImmersiveRPCKit を使う場合は、追加パッケージ [SceneReconstructionMappingKitRPC](Integrations/SceneReconstructionMappingKitRPC/README.md)（ImmersiveRPCKit 0.1.0 以降）がこの接続を行います。自前でつなぐ場合は、`Data` を `Codable` なパラメータに入れて broadcast / unicast するメソッドを 1 つ定義し、受け手のハンドラから `space.receive(_:from:)` を呼んでください。順序が入れ替わったり欠けたりしたら、受け手が自動で全量同期を頼みます（`.reliable` 推奨）。

全員宛てのメッセージは送り手ごとの通し番号で取りこぼしを検出します。`.peer` 宛てのメッセージ（全量同期の返信など）は通し番号を進めないので、受け取らなかったほかの端末が取りこぼしと誤認することはありません。古い番号や重複したメッセージは捨てます。

端末の発見・接続・離脱の検出はアプリの担当です。ライブラリは `receive(_:from:)` に渡された名前で端末を区別するだけなので、名前は端末ごとに一意で、接続中に変わらないもの（ImmersiveRPCKit の `peerId` など）を使ってください。`MCPeerID.displayName` は重複することがあります。

### 3. ARKit とイマーシブ空間（RealityKit）

```swift
struct SharedImmersiveView: View {
    @Environment(AppModel.self) private var model

    var body: some View {
        RealityView { content in
            let root = Entity()
            root.components.set(SharedSpaceRootComponent(space: model.space))
            content.add(root)
            // 共有コンテンツは root の子にして、共有座標（基準端末のワールド座標）で置く
            root.addChild(sharedObject)
        }
        .task {
            do {
                try await model.session.run([model.capture.provider, model.worldTracking])
            } catch { return }
            model.space.start()                          // 差分の配信（ホスト）と継続的な補正（ゲスト）
            await model.capture.run(feeding: model.space)
        }
    }
}
```

`SharedSpaceRootSystem` が毎フレーム表示用の変換を進め、平滑化済みの「共有座標 → 自端末」変換を `root` に適用します。1 フレームあたりの処理は行列の補間だけです。

### RealityKit を使わない場合

`SceneReconstructionMappingKitRealityKit` は使わず、描画ループから毎フレーム平滑化を進めて、共有コンテンツのモデル行列に掛けます。
`space.presentation`（`SharedSpacePresentation`）はスレッド安全なので、**CompositorServices の描画スレッドから直接**呼べます。メインスレッドを待つことはありません。

```swift
// メインスレッドで 1 回取り出して、描画スレッドへ渡す
let presentation = model.space.presentation

// 描画スレッドで毎フレーム 1 回
let frame = presentation.advance(deltaTime: dt)
let modelMatrix = frame.localFromReference * sharedObject.referenceTransform

// 注目点（デバイスの位置など）も描画スレッドから設定できる
presentation.pivot = deviceAnchor.originFromAnchorTransform.translation
```

`advance(deltaTime:)` は 1 フレームに 1 回だけ呼んでください（複数の場所から呼ぶと、その分速く動きます）。

ARKit の部分（`SceneMeshCapture` と `session.run`）は RealityKit を使う場合と同じです。`MeshAnchor` 以外の点群を使う場合は、`MeshPatch(id:originFromAnchor:localPoints:)` を作って `space.updateLocalMesh(_:)` に渡します。

### 4. 任意のタイミングで変換行列を作る

```swift
// 基準端末: 今のメッシュをすべて送る
model.space.sendFullSync()

// 追従端末: 今すぐ位置合わせ（品質を満たせば、確認を待たずに採用）
let decision = await model.space.alignNow()
if let matrix = model.space.estimatedReferenceFromLocal { /* 自端末 → 共有座標 */ }
```

手で合わせた行列（ImmersiveRPCKit の行列など）がある場合は、初期値として渡すと大域探索を省けます。

```swift
await model.space.alignNow(initialGuess: handCalibratedMatrix)
```

`SceneRegistration.align(local:reference:initialGuess:)` を直接呼べば、`SharedCoordinateSpace` を使わずに点群同士の変換だけを求めることもできます。

### 5. 座標の変換

```swift
// 手で置いた位置（自端末ワールド座標）を共有座標にして送る
let shared = model.space.convertToReference(localTransform)

// 受け取った共有座標を自端末で使う（root の子にするなら変換は不要）
let local = model.space.convertToLocal(sharedTransform)
```

既定は表示中の変換（`.presented`）を使うので、ユーザーが手で置いた場所と見た目が一致します。物理的により正確な最新の推定値が欲しいときは `using: .estimated` を指定します。

### 6. 注目点の更新（任意）

ユーザーの周りほど正確に追従させたいときは、デバイスの位置を注目点に入れます。

```swift
if let device = model.worldTracking.queryDeviceAnchor(atTimestamp: CACurrentMediaTime()) {
    model.space.presentationPivot = device.originFromAnchorTransform.translation
}
```

`configuration.refinementRadius` を設定すると、継続的な補正で注目点の周りのメッシュだけを使います。

---

### 7. 参加・離脱とホストの引き継ぎ

| 出来事 | アプリがすること | ライブラリがすること |
| --- | --- | --- |
| 端末が参加 | 接続して `.follower(referencePeer: ホスト)` で作る | ホストのメッシュを持っていなければ全量同期を頼み、初回探索で合わせる |
| ゲストが離脱 | `removePeer(名前)` | その端末のメッシュを捨てる。他の端末には影響しない |
| ホストが離脱 | 残った端末から新しいホストを 1 台選び、その端末で `promoteToReference()`、他の端末で `followReference(新ホスト)`。全員で `removePeer(旧ホスト)` | 新ホストは引き継いだ時点の推定値を固定し、自分のメッシュを**共有座標に直して**配り直す。他の端末は推定値を保ったまま新ホストのメッシュで補正を続ける |

```swift
// 旧ホストの切断を検知したとき（新ホストの選び方はアプリで決める。例: 名前が最小の端末）
space.removePeer(oldHost)
if newHost == myName {
    space.promoteToReference()   // 位置合わせ済みでなければ false
} else {
    space.followReference(newHost)
}
```

- 共有座標は変わらないので、引き継ぎの前後でどの端末のコンテンツも動きません。後から参加した端末も、元のホストの共有座標にそろいます
- 新ホストの推定誤差（数 mm〜数 cm）は以後の基準に引き継がれます。他の端末はそれに合わせて、表示上ゆっくり補正されます
- 引き継げるのは位置合わせ済みの端末だけです
- ホストが **ARKit セッションを開き直す**と、共有座標そのものが新しくなります（`beginLocalSession()`）。追従端末では `onReferenceSessionChanged` が呼ばれて推定値がリセットされ、古い共有座標のコンテンツは意味を持たなくなります

## 端末間の変換（PeerCoordinateSolver）

全員が自分のメッシュを自分のワールド座標のまま配り、受け取った相手ごとに変換を推定します。ホストの引き継ぎはありません。

```swift
let solver = PeerCoordinateSolver()
solver.send = { data, destination in /* アプリの通信路で送る */ }
// 受信したら
solver.receive(data, from: peerName)

// ARKit のメッシュを流し込む
Task { await capture.run(feeding: solver) }
```

継続的な処理は、必要なものだけ始めます。どちらも始めなければ、すべて任意のタイミングで呼び出すだけで動きます。

| メソッド | 内容 |
| --- | --- |
| `startPublishing()` | 自端末のメッシュの変化を 1 秒ごとに全員へ配る（手動なら `flushOutgoing()` / `sendFullSync(to:)`） |
| `startRefinement()` | 2 秒ごとに、補正が必要な相手を 1 台ずつ順に合わせる（手動なら `align(with:)` / `refineAll()`） |
| `start()` / `stop()` | 両方を始める・止める |

### コンテンツの置き方

コンテンツは**置いた端末（持ち主）のワールド座標**で持ち、ほかの端末は持ち主との変換を掛けて表示します。

```swift
// 自分が置いた: 自端末の座標のまま（補正の影響を受けない）
mine.transform = Transform(matrix: worldTransform)

// B が置いた: B の座標の値を、B 用の親の子に置く
let rootB = Entity()
rootB.components.set(PeerSpaceRootComponent(solver: solver, peer: "B"))  // PeerSpaceRootSystem.registerTypes() を起動時に 1 回
rootB.addChild(objectPlacedByB)  // transform は B の座標の値をそのまま

// 値として変換するとき
let local = solver.convert(transformFromB, fromPeer: "B")
let forB = solver.convert(localTransform, toPeer: "B")
```

- 同じ人が置いたもの同士は常に同じ 1 つの変換で動くので、互いの位置関係は崩れません
- ほかの人のコンテンツに合わせて置くもの（ラベルを指す矢印など）は、そのコンテンツの子として置き、親の持ち主の座標に入れます
- Metal では、描画スレッドで毎フレーム `solver.presentation.advance(deltaTime:)` を 1 回呼び、`localFromPeer[持ち主]` を持ち主ごとのモデル行列に掛けます。CPU が扱うのは参加人数分の行列だけです

### 参加・離脱

| 出来事 | アプリがすること | ライブラリの動き |
| --- | --- | --- |
| 端末が参加 | 新しい端末に `sendFullSync(to: .peer(名前))` | 受け取った側は、次の補正（または `align(with:)`）で合わせる |
| 端末が離脱 | `removePeer(名前)` | 既定では推定値を残すので、抜けた人のコンテンツは最後の位置に留まる（`keepsAlignment: false` で捨てる） |
| 相手が ARKit セッションを開き直した | `onPeerSessionChanged` で、その人の古いコンテンツを扱う | その相手との推定値だけリセットされる |

### 負荷

全員がメッシュを配るので、`SharedCoordinateSpace` より通信量と計算量が増えます。8 台・部屋 1 つで、初回の受信量は 1 台あたり約 7.5MB（`SharedCoordinateSpace` では約 1MB）です。補正は 1 回の間隔で相手 1 台分だけ行うので、CPU の使用は相手の数が増えても平らなままで、そのぶん 1 台あたりの補正の間隔が延びます。

## 状態の見方

| プロパティ | 内容 |
| --- | --- |
| `status` | `.waitingForMesh` / `.searching` / `.tracking` / `.degraded` |
| `lastResult` | 直近の推定（`quality.fitness`, `quality.rmse`, `confidence`, `isAmbiguous`, `quality.isDegenerate`） |
| `lastDecision` | 採否（`.initialized` / `.fused` / `.relocalized` / `.awaitingConfirmation(n)` / `.rejected(reason)`） |
| `isPresentationSettling` | 表示用の変換が目標へ移動中 |

- `.rejected(.ambiguous)` が続く: 対称な部屋で向きが決まりません。家具など非対称なものが見える方へ向いてもらうか、`alignNow(initialGuess:)` で近似値を与えてください
- `quality.isDegenerate`: 床しか見えないなど、決まらない方向があります（その方向は更新していません）
- 基準端末が ARKit セッションを開き直すと共有座標そのものが変わります。`onReferenceSessionChanged` が呼ばれ、推定値はリセットされます

## 調整できる主な値

| 設定 | 既定値 | 意味 |
| --- | --- | --- |
| `registration.icp.degreesOfFreedom` | `.gravityAligned` | `.full` で 6 自由度 |
| `registration.global.conflictPenalty` | 5 | 矛盾する点の減点。大きいほど取り違えに強く、動いた家具などに弱い |
| `registration.minimumConfidence` | 0.4 | これ未満を `isAmbiguous` にする |
| `acceptance.minimumFitness` / `maximumRMSE` | 0.3 / 3cm | 採用の下限 |
| `acceptance.jumpDisplacement` / `jumpAngle` | 15cm / 5° | これを超える補正は確認待ち |
| `acceptance.confirmationsRequired` | 3 | 確認に必要な一致回数 |
| `acceptance.fusionGain` | 0.35 | 小さな補正を混ぜる割合 |
| `smoothing.maximumLinearSpeed` / `maximumAngularSpeed` | 8cm/s / 4°/s | 表示の動く速さの上限 |
| `smoothing.startDistance` | 4mm | これ未満の補正は表示に反映しない |
| `refinementInterval` / `publishInterval` | 2s / 1s | 補正・配信の間隔 |
| `refinementPriority` | `.utility` | 継続的な補正の優先度（`alignNow` は `.userInitiated`） |

## 通信量と処理の負荷

1 点 15 バイト（位置 Float32×3 + 法線 Int8×3）を 5cm ボクセルで間引き、LZFSE で圧縮して送ります。部屋 1 つで初回の全量同期が 1MB 前後です。その後は更新された `MeshAnchor` の分だけを 1 秒ごとにまとめて送ります。

- **メッシュを配信するのはホストだけ**です。ゲストは自分のメッシュを送らないので、人数が増えても各端末が受け取るのはホストの 1 本だけです。ゲストはホストを引き継いだときに初めて、共有座標に直した自分のメッシュを配ります
- メインスレッドの外で動くもの: `MeshAnchor` の間引き、位置合わせ（ICP・大域探索）、メッセージのエンコード・デコード
- メインスレッドで動くもの: 受け取ったパッチの辞書への反映、採否の判定など、どれも軽い処理だけ
- 送受信は内部で順序を保つので、`send` と `receive` は届いた順に呼べば十分です。処理待ちが残っているかは `hasPendingMessages`、終わるまで待つには `waitForPendingMessages()` を使います

Mac（Apple Silicon、release ビルド）での目安: 全量同期のエンコード約 23ms、1 パッチのエンコード約 0.8ms、補正 1 回約 0.13s、初回の大域探索約 0.7s。いずれもメインスレッドの外で動きます。

## テスト

```bash
swift test -c release
```

家具のある合成の部屋で、次の内容を確認しています。

- 初期値なしで変換を復元できる（誤差数 mm）
- 部分的にしか重ならない場合でも 180° の取り違えをしない
- 床しか見えない場合を退化として扱う
- 補正が表示上ゆっくり反映される
- 3 台が同じ共有座標にそろい、ホストが抜けても引き継げる（引き継ぎ後に参加した端末も元の共有座標にそろう）
- ホストが ARKit セッションを開き直したときにリセットされる
- 表示用の変換を別スレッドから進めながら、補正を続けられる

実機のメッシュは合成データよりノイズが大きく欠けもあるので、しきい値は実機で調整してください。
