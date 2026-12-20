# SceneReconstructionMappingKitRPC

[SceneReconstructionMappingKit](../../README.md) のメッシュ同期を、[ImmersiveRPCKit](https://github.com/kanakanho/ImmersiveRPCKit) の通信で送受信するための追加パッケージです。

- `SharedCoordinateSpace` / `PeerCoordinateSolver` の `send` / `receive` を ImmersiveRPCKit の Entity（`MeshSyncEntity`）につなぎます
- ImmersiveRPCKit の Peer ID（`Int`）と、端末の名前（`String`）を対応させます（`MeshSyncPeerName`）
- 切断した端末の `removePeer`、途中参加した端末への全量同期を自動で行います。`SharedCoordinateSpace` では、ホストが抜けたときの引き継ぎも行います

| ブリッジ | つなぐもの |
| --- | --- |
| `SharedCoordinateSpaceRPCBridge` | `SharedCoordinateSpace`（全員がホストの座標に従う） |
| `PeerCoordinateSolverRPCBridge` | `PeerCoordinateSolver`（ホストなし。相手ごとに変換を推定する） |

ImmersiveRPCKit 0.1.0 以降（再送がなく、`RPCModel` が `MainActor` に縛られないバージョン）を前提にしています。

| 項目     | バージョン |
| -------- | ---------- |
| visionOS | 26.0+      |
| Swift    | 6.2+       |

ImmersiveRPCKit が visionOS 専用のため、このパッケージも visionOS 専用です。

## インストール

```swift
dependencies: [
    .package(path: "../SceneReconstructionMappingKit"),
    .package(path: "../SceneReconstructionMappingKit/Integrations/SceneReconstructionMappingKitRPC"),
],
targets: [
    .target(
        name: "YourApp",
        dependencies: [
            .product(name: "SceneReconstructionMappingKit", package: "SceneReconstructionMappingKit"),
            .product(name: "SceneReconstructionMappingKitRPC", package: "SceneReconstructionMappingKitRPC"),
        ]
    ),
]
```

### ImmersiveRPCKit の参照先

`Package.swift` では、ImmersiveRPCKit をバージョン指定で参照しています。

```swift
.package(url: "https://github.com/kanakanho/ImmersiveRPCKit.git", from: "0.1.0"),
```

ImmersiveRPCKit は `unsafeFlags`（`-DACCELERATE_NEW_LAPACK`）を使っていますが、Xcode 27.2 ではバージョン指定のままビルドできることを確認しています。

ImmersiveRPCKit を手元で同時に開発するときは、隣に置いたローカルのパッケージに置き換えます。

```swift
.package(path: "../../../ImmersiveRPCKit"),
```

---

## 使い方

### 1. ハンドラを作って RPCModel に登録する

`RPCModel` は初期化時に Entity の登録を求めるので、先に `MeshSyncRPCHandler` を作り、`registration` を `entities` に加えます。

```swift
import ImmersiveRPCKit
import SceneReconstructionMappingKit
import SceneReconstructionMappingKitRPC

@MainActor
final class AppModel {
    let sendWrapper = ExchangeDataWrapper()
    let receiveWrapper = ExchangeDataWrapper()
    let peerWrapper = MCPeerIDUUIDWrapper()

    let peerManager: PeerManager
    let rpcModel: RPCModel

    let meshSyncHandler = MeshSyncRPCHandler()
    let space: SharedCoordinateSpace
    let bridge: SharedCoordinateSpaceRPCBridge

    init(isHost: Bool) {
        peerManager = PeerManager(
            sendExchangeDataWrapper: sendWrapper,
            receiveExchangeDataWrapper: receiveWrapper,
            mcPeerIDUUIDWrapper: peerWrapper,
            serviceType: "MyApp"
        )
        rpcModel = RPCModel(
            sendExchangeDataWrapper: sendWrapper,
            receiveExchangeDataWrapper: receiveWrapper,
            mcPeerIDUUIDWrapper: peerWrapper,
            entities: [
                meshSyncHandler.registration,
                // ほかの Entity もここに並べる
            ]
        )

        // ホストがまだわからない端末は unknownPeerName で始める。ホストからメッセージが届くと自動で参照先が決まる
        space = SharedCoordinateSpace(
            role: isHost ? .reference : .follower(referencePeer: SharedCoordinateSpaceRPCBridge.unknownPeerName)
        )

        // 2. ブリッジを作る（space.send はブリッジが設定する）
        bridge = SharedCoordinateSpaceRPCBridge(space: space, rpcModel: rpcModel, handler: meshSyncHandler)
    }
}
```

### 3. メッシュを流して同期を始める

ここからは SceneReconstructionMappingKit 単体のときと同じです（[本体の README](../../README.md) を参照）。

```swift
peerManager.start()
space.start()

// ARKitSession で capture.provider を動かしたうえで
let capture = SceneMeshCapture()
await capture.run(feeding: space)
```

ブリッジは `bridge` を保持しているあいだだけ動きます。止めるときは `bridge.detach()` を呼びます。

---

## 端末の名前

`SharedCoordinateSpace` は端末を `String` の名前で区別します（`Role.follower(referencePeer:)`、`remoteMaps` のキーなど）。
ブリッジは ImmersiveRPCKit の Peer ID（`mcPeerIDUUIDWrapper.mine.hash`）を 10 進の文字列にしたものを名前に使います。

```swift
let name = SharedCoordinateSpaceRPCBridge.peerName(for: peerId)   // 12345 → "12345"
let peerId = SharedCoordinateSpaceRPCBridge.peerID(for: name)     // "12345" → 12345

space.remoteMaps[SharedCoordinateSpaceRPCBridge.peerName(for: hostPeerId)]
bridge.localPeerID        // 自端末の Peer ID
bridge.referencePeerID    // 現在のホストの Peer ID（自端末がホストなら自端末）
bridge.connectedPeerIDs   // 接続中の相手（小さい順）
```

---

## 参加・離脱・ホストの引き継ぎ

ImmersiveRPCKit には接続・切断のコールバックがないので、ブリッジは `rpcModel.mcPeerIDUUIDWrapper.standby` の変化を Observation で監視しています。

| できごと | ブリッジが行うこと |
| --- | --- |
| 端末が接続した | 自端末がホストなら全量同期を送る。`onPeerJoined` を呼ぶ |
| ホストからメッセージが届いた | 自端末が追従端末で、参照中のホストがつながっていない（未定・切断済み）なら、送り手を `followReference` する |
| 端末が切断した | `space.removePeer` を呼ぶ。参照中のホストだったら `handoverPolicy` に従って引き継ぐ。`onPeerLeft` を呼ぶ |

### 引き継ぎ方（`Configuration.handoverPolicy`）

| 値 | 動作 |
| --- | --- |
| `.smallestPeerID`（既定） | 残った端末（自端末を含む）のうち Peer ID が最も小さい端末がホストになる。どの端末でも同じ結果になるので、相談せずに決まる |
| `.custom { candidates in ... }` | 候補の Peer ID（小さい順）から新しいホストを選ぶ。`nil` を返すと何もしない |
| `.manual` | 何もしない。アプリが `bridge.handOver(to:)` を全端末で呼ぶ |

```swift
var configuration = SharedCoordinateSpaceRPCBridge.Configuration()
configuration.handoverPolicy = .manual
let bridge = SharedCoordinateSpaceRPCBridge(space: space, rpcModel: rpcModel, handler: meshSyncHandler, configuration: configuration)

bridge.onPeerLeft = { peerId in
    // アプリの方針で新しいホストを決める
    if peerId == currentHost { bridge.handOver(to: chooseNextHost()) }
}
```

`handOver(to:)` は、自端末を指定すると `promoteToReference()`、ほかの端末を指定すると `followReference(_:)` を呼びます。

> [!NOTE]
> ホストになれるのは位置合わせが済んだ端末だけです。選ばれた端末が位置合わせ前だと `promoteToReference()` が失敗し、その端末で `onHandoverFailed` が呼ばれます。
> ほかの端末はその端末を参照したまま待つので、`.smallestPeerID` で困る場合は `.custom` や `.manual` で位置合わせ済みの端末を選んでください。

### そのほかの設定

| プロパティ | 既定 | 内容 |
| --- | --- | --- |
| `removesDisconnectedPeers` | `true` | 切断した端末を `space.removePeer` で取り除く |
| `sendsFullSyncToNewPeers` | `true` | 自端末がホストのとき、新しく接続した端末に全量同期を送る |
| `followsAnnouncedReference` | `true` | ホストを知らない追従端末が、ホストから届いたメッセージの送り手を参照する |

---

## PeerCoordinateSolver をつなぐ

ハンドラの登録は `SharedCoordinateSpace` と同じです。ホストも引き継ぎもないので、設定は少なくなります。

```swift
let meshSyncHandler = MeshSyncRPCHandler()
let rpcModel = RPCModel(..., entities: [meshSyncHandler.registration])  // メインスレッドで作る

let solver = PeerCoordinateSolver()
let bridge = PeerCoordinateSolverRPCBridge(solver: solver, rpcModel: rpcModel, handler: meshSyncHandler)
solver.start()  // 配信と継続的な補正。必要なものだけ始めてもよい

// B（Peer ID）が置いたコンテンツを自端末の座標で表示する
let local = bridge.localFromPeer(peerIDOfB).map { $0 * transformInB }
```

| 出来事 | ブリッジの動き |
| --- | --- |
| ブリッジを作った | すでにつながっている端末に、自端末のメッシュをすべて送る |
| 端末が参加 | その端末に自端末のメッシュをすべて 1 対 1 で送り、`onPeerJoined` を呼ぶ |
| 端末が離脱 | `solver.removePeer` を呼び（既定では推定値は残す）、`onPeerLeft` を呼ぶ |

| 設定（`Configuration`） | 既定 | 内容 |
| --- | --- | --- |
| `sendsFullSyncToNewPeers` | `true` | 新しく接続した端末に、自端末のメッシュをすべて送る |
| `removesDisconnectedPeers` | `true` | 切断した端末を `solver.removePeer` で取り除く |
| `keepsAlignmentOfDisconnectedPeers` | `true` | 切断した端末との推定値を残す（その端末が置いたコンテンツを最後の位置に表示し続ける） |

## 通信の中身と注意点

- メッセージは `MeshSyncEntity`（`codingKey = "sceneReconstructionMeshSync"`）で送ります
  - 全員宛て: `BroadcastMethod.mesh(MeshSyncRPCPayload)` を `run(syncAll:)` で送る。ImmersiveRPCKit の仕様で自端末のハンドラも呼ばれますが、ブリッジが自分発のメッセージを無視します
  - 1 対 1: `UnicastMethod.mesh(MeshSyncRPCPayload)` を `run(remoteOnly:)` で送る。宛先が自分でないメッセージは無視します
- `MeshSyncRPCPayload` には送り手の Peer ID を入れています。ImmersiveRPCKit はハンドラに送り手を渡さないためです
- **再送はしません**（ImmersiveRPCKit に再送の仕組みがないため）。取りこぼしは受け手が通し番号で検出して全量同期を頼み直します
- **受け取るスレッド**: ImmersiveRPCKit は、受け取ったリクエストを `RPCModel` を作ったアクター上で処理します。SwiftUI などメインスレッドで作れば、そのままブリッジに渡ります。ほかのスレッドで呼ばれた場合は、ハンドラがメインスレッドに渡し直します（このとき順序が入れ替わることがありますが、取りこぼしと同じく検出されます）
- **全量同期の返信や途中参加した端末への全量同期は 1 対 1 で送ります**。1 対 1 のメッセージは `SharedCoordinateSpace` の通し番号を進めないので、ほかの追従端末が取りこぼしと誤認することはありません
- **大きさ**: ImmersiveRPCKit は JSON で送るので、圧縮済みのバイト列が Base64 になり約 4/3 倍になります。1 メッセージは圧縮前で 256KB 程度が上限の目安です
- **メインスレッドの負荷**: `MeshSyncMessage` のエンコード・デコードはメインスレッドの外で行いますが、ImmersiveRPCKit の JSON のエンコード・デコードはメインスレッドで行われます。全量同期のように大きなメッセージが続くと、描画が詰まる可能性があります
- **通信の信頼性**: ImmersiveRPCKit の `PeerManager` は MultipeerConnectivity の `.unreliable` で送ります。順序が入れ替わったり欠けたりすると、そのたびに全量同期を頼み直します。大きなメッセージが `.unreliable` で届きにくい場合は、送る頻度（`SharedCoordinateSpace.Configuration.publishInterval`）を下げてください

## テスト

visionOS シミュレータで実行します。

```sh
cd Integrations/SceneReconstructionMappingKitRPC
xcodebuild test -scheme SceneReconstructionMappingKitRPC \
    -destination 'platform=visionOS Simulator,name=Apple Vision Pro'
```

テストでは `MeshSyncRPCTransport` に準拠した疑似通信路を使い、名前の対応、ルーティング、途中参加、ホストの引き継ぎ、`PeerCoordinateSolver` のメッシュ交換、メインスレッド以外からの受信を確かめています。
