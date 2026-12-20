//
//  PeerSpaceRoot.swift
//  SceneReconstructionMappingKitRealityKit
//

#if os(visionOS)
    import RealityKit
    import SceneReconstructionMappingKit

    /// このコンポーネントを付けたエンティティは、毎フレーム「`peer` の端末の座標 → 自端末の座標」の変換（平滑化済み）に置かれる。
    /// `peer` が置いたコンテンツはこのエンティティの子にし、`peer` の端末の座標の位置で配置する。
    ///
    /// 自端末が置いたコンテンツには付けない（自端末の座標のまま置けば、補正の影響を受けない）。
    /// `peer` とまだ位置合わせしていない間は変換を更新しない。表示を控えるかどうかは、
    /// アプリが `solver.alignments[peer]?.status` を見て決める。
    ///
    /// ```swift
    /// PeerSpaceRootSystem.registerTypes()  // 起動時に 1 回
    /// let rootB = Entity()
    /// rootB.components.set(PeerSpaceRootComponent(solver: solver, peer: "B"))
    /// content.add(rootB)
    /// rootB.addChild(objectPlacedByB)  // objectPlacedByB.transform は B の端末の座標
    /// ```
    public struct PeerSpaceRootComponent: Component {
        public let presentation: PeerTransformPresentation
        public let peer: String

        @MainActor
        public init(solver: PeerCoordinateSolver, peer: String) {
            presentation = solver.presentation
            self.peer = peer
        }

        public init(presentation: PeerTransformPresentation, peer: String) {
            self.presentation = presentation
            self.peer = peer
        }
    }

    /// `PeerSpaceRootComponent` を持つエンティティの変換を毎フレーム更新する
    public struct PeerSpaceRootSystem: System {
        private static let query = EntityQuery(where: .has(PeerSpaceRootComponent.self))

        public init(scene: Scene) {}

        public func update(context: SceneUpdateContext) {
            // 同じ presentation を使うエンティティが複数あっても、1 フレームに 1 回だけ進める
            var snapshots: [ObjectIdentifier: PeerTransformPresentation.Snapshot] = [:]
            for entity in context.entities(matching: Self.query, updatingSystemWhen: .rendering) {
                guard let component = entity.components[PeerSpaceRootComponent.self] else { continue }
                let key = ObjectIdentifier(component.presentation)
                let snapshot = snapshots[key] ?? component.presentation.advance(deltaTime: context.deltaTime)
                snapshots[key] = snapshot
                if let transform = snapshot.localFromPeer[component.peer] {
                    entity.setTransformMatrix(transform, relativeTo: nil)
                }
            }
        }
    }

    extension PeerSpaceRootSystem {
        /// `PeerSpaceRootComponent` と `PeerSpaceRootSystem` を登録する（起動時に 1 回）
        @MainActor
        public static func registerTypes() {
            PeerSpaceRootComponent.registerComponent()
            PeerSpaceRootSystem.registerSystem()
        }
    }
#endif
