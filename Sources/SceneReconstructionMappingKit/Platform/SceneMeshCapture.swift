//
//  SceneMeshCapture.swift
//  SceneReconstructionMappingKit
//

#if os(visionOS)
    import ARKit
    import Foundation
    import Metal
    import simd

    /// `SceneReconstructionProvider` のメッシュを間引いて `SharedCoordinateSpace` または `PeerCoordinateSolver` に流し込む
    ///
    /// ```swift
    /// let capture = SceneMeshCapture()
    /// try await session.run([capture.provider, worldTracking])
    /// await capture.run(feeding: space)
    /// ```
    public final class SceneMeshCapture: Sendable {
        public let provider: SceneReconstructionProvider
        /// アンカー内で点をまとめるボクセル幅 (m)
        public let voxelSize: Float

        public init(modes: [SceneReconstructionProvider.Mode] = [], voxelSize: Float = 0.05) {
            provider = SceneReconstructionProvider(modes: modes)
            self.voxelSize = voxelSize
        }

        public static var isSupported: Bool { SceneReconstructionProvider.isSupported }

        /// アンカーの更新を受け取り続ける（タスクがキャンセルされるか、プロバイダが止まるまで戻らない）
        public func run(feeding space: SharedCoordinateSpace) async {
            await run(
                begin: { await space.beginLocalSession() },
                update: { await space.updateLocalMesh($0) },
                remove: { await space.removeLocalMesh(id: $0) }
            )
        }

        /// `PeerCoordinateSolver` に流し込む
        public func run(feeding solver: PeerCoordinateSolver) async {
            await run(
                begin: { await solver.beginLocalSession() },
                update: { await solver.updateLocalMesh($0) },
                remove: { await solver.removeLocalMesh(id: $0) }
            )
        }

        /// メッシュの間引きは呼び出し元（メインスレッドの外）で行い、結果だけをメインスレッドに渡す
        private func run(
            begin: () async -> Void,
            update: (MeshPatch) async -> Void,
            remove: (UUID) async -> Void
        ) async {
            await begin()
            for await anchorUpdate in provider.anchorUpdates {
                switch anchorUpdate.event {
                case .added, .updated:
                    await update(MeshPatch(anchor: anchorUpdate.anchor, voxelSize: voxelSize))
                case .removed:
                    await remove(anchorUpdate.anchor.id)
                }
            }
        }
    }

    extension MeshPatch {
        /// `MeshAnchor` の頂点と法線をアンカー座標のまま間引いてパッチにする
        public init(anchor: MeshAnchor, voxelSize: Float = 0.05) {
            let geometry = anchor.geometry
            let vertices = geometry.vertices
            let normals = geometry.normals
            var points: [SurfacePoint] = []
            points.reserveCapacity(vertices.count)
            if vertices.format == .float3, normals.format == .float3, normals.count == vertices.count {
                let vBase = vertices.buffer.contents().advanced(by: vertices.offset)
                let nBase = normals.buffer.contents().advanced(by: normals.offset)
                for i in 0..<vertices.count {
                    let v = vBase.advanced(by: i * vertices.stride).assumingMemoryBound(to: Float.self)
                    let n = nBase.advanced(by: i * normals.stride).assumingMemoryBound(to: Float.self)
                    let normal = SIMD3<Float>(n[0], n[1], n[2])
                    let length = simd_length(normal)
                    guard length > 0 else { continue }
                    points.append(SurfacePoint(position: SIMD3<Float>(v[0], v[1], v[2]), normal: normal / length))
                }
            }
            self.init(
                id: anchor.id,
                originFromAnchor: anchor.originFromAnchorTransform,
                localPoints: PointCloud(points: points).voxelDownsampled(voxelSize: voxelSize).points
            )
        }
    }
#endif
