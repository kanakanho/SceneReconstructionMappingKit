//
//  SharedSpaceRoot.swift
//  SceneReconstructionMappingKitRealityKit
//

#if os(visionOS)
    import RealityKit
    import SceneReconstructionMappingKit

    /// このコンポーネントを付けたエンティティは、毎フレーム「共有座標 → 自端末ワールド座標」の変換（平滑化済み）に置かれる。
    /// 共有コンテンツはこのエンティティの子にし、共有座標の位置で配置する。
    ///
    /// ```swift
    /// SharedSpaceRootSystem.registerTypes()  // 起動時に 1 回
    /// let root = Entity()
    /// root.components.set(SharedSpaceRootComponent(space: space))
    /// content.add(root)
    /// root.addChild(sharedObject)  // sharedObject.transform は共有座標
    /// ```
    public struct SharedSpaceRootComponent: Component {
        public let presentation: SharedSpacePresentation

        @MainActor
        public init(space: SharedCoordinateSpace) {
            presentation = space.presentation
        }

        public init(presentation: SharedSpacePresentation) {
            self.presentation = presentation
        }
    }

    /// `SharedSpaceRootComponent` を持つエンティティの変換を毎フレーム更新する。
    /// 計算は軽く（行列の補間のみ）、重い位置合わせはメインスレッドの外で別に動く
    public struct SharedSpaceRootSystem: System {
        private static let query = EntityQuery(where: .has(SharedSpaceRootComponent.self))

        public init(scene: Scene) {}

        public func update(context: SceneUpdateContext) {
            // 同じ共有座標を使うエンティティが複数あっても、1 フレームに 1 回だけ進める
            var snapshots: [ObjectIdentifier: SharedSpacePresentation.Snapshot] = [:]
            for entity in context.entities(matching: Self.query, updatingSystemWhen: .rendering) {
                guard let presentation = entity.components[SharedSpaceRootComponent.self]?.presentation else { continue }
                let key = ObjectIdentifier(presentation)
                let snapshot = snapshots[key] ?? presentation.advance(deltaTime: context.deltaTime)
                snapshots[key] = snapshot
                entity.setTransformMatrix(snapshot.localFromReference, relativeTo: nil)
            }
        }
    }

    extension SharedSpaceRootSystem {
        /// `SharedSpaceRootComponent` と `SharedSpaceRootSystem` を登録する（起動時に 1 回）
        @MainActor
        public static func registerTypes() {
            SharedSpaceRootComponent.registerComponent()
            SharedSpaceRootSystem.registerSystem()
        }
    }
#endif
