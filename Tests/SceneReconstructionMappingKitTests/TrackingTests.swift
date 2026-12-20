import Foundation
import Testing
import simd

@testable import SceneReconstructionMappingKit

@Suite("同期と追従")
struct TrackingTests {
    @Test("パッチのバイナリ表現を往復できる")
    func patchRoundTrip() throws {
        let points = (0..<100).map { i in
            SurfacePoint(position: SIMD3(Float(i) * 0.01, -1.5, 2.25), normal: simd_normalize(SIMD3(1, Float(i % 3), -1)))
        }
        let patch = MeshPatch(id: UUID(), originFromAnchor: SyntheticRoom.truth, localPoints: points)
        let message = MeshSyncMessage(frameID: UUID(), isReferenceFrame: true, sequence: 7, payload: .patches([patch]))
        let decoded = try MeshSyncMessage(data: message.encoded())
        guard case .patches(let patches) = decoded.payload else {
            Issue.record("wrong payload")
            return
        }
        #expect(decoded.sequence == 7)
        #expect(patches[0].originFromAnchor == patch.originFromAnchor)
        for (a, b) in zip(patches[0].localPoints, points) {
            #expect(a.position == b.position)
            #expect(simd_distance(a.normal, b.normal) < 0.02)
        }
    }

    @Test("表示用の変換は速度の上限を守って目標に近づく")
    func smootherRespectsSpeedLimit() {
        var smoother = TransformSmoother()
        smoother.snap(to: matrix_identity_float4x4)
        let target = simd_float4x4(yaw: 0, translation: SIMD3(0.2, 0, 0))
        let dt = 1.0 / 90
        var previous = matrix_identity_float4x4
        for _ in 0..<(90 * 10) {
            let next = smoother.step(toward: target, pivot: .zero, deltaTime: dt)
            let moved = simd_distance(next.translation, previous.translation)
            #expect(moved <= smoother.configuration.maximumLinearSpeed * Float(dt) + 1e-5)
            previous = next
        }
        #expect(simd_distance(previous.translation, target.translation) < 0.001)
    }

    @Test("ごく小さな補正は表示に反映しない")
    func smootherDeadband() {
        var smoother = TransformSmoother()
        smoother.snap(to: matrix_identity_float4x4)
        let target = simd_float4x4(yaw: 0, translation: SIMD3(0.002, 0, 0))
        let result = smoother.step(toward: target, pivot: .zero, deltaTime: 1)
        #expect(result == matrix_identity_float4x4)
    }

    @Test("大きな補正は連続して一致したときだけ採用する")
    func filterRequiresConfirmationForJumps() {
        var filter = AlignmentFilter()
        let policy = AlignmentAcceptancePolicy()
        let probes: [SIMD3<Float>] = [.zero, SIMD3(1, 0, 1)]
        func result(_ m: simd_float4x4) -> AlignmentResult {
            AlignmentResult(
                referenceFromLocal: m,
                quality: AlignmentQuality(fitness: 0.8, rmse: 0.01, inlierCount: 1000, sourceCount: 1200, isDegenerate: false),
                method: .refinement, confidence: 1, isAmbiguous: false, timestamp: Date())
        }
        #expect(filter.consider(result(matrix_identity_float4x4), probes: probes, policy: policy) == .initialized)
        let small = simd_float4x4(yaw: 0, translation: SIMD3(0.02, 0, 0))
        #expect(filter.consider(result(small), probes: probes, policy: policy) == .fused)
        let jump = simd_float4x4(yaw: 0, translation: SIMD3(0.5, 0, 0))
        #expect(filter.consider(result(jump), probes: probes, policy: policy) == .awaitingConfirmation(1))
        #expect(filter.consider(result(jump), probes: probes, policy: policy) == .awaitingConfirmation(2))
        #expect(filter.consider(result(jump), probes: probes, policy: policy) == .relocalized)
        #expect(filter.estimate == jump)

        var bad = result(small)
        bad.quality.fitness = 0.1
        #expect(filter.consider(bad, probes: probes, policy: policy) == .rejected(.lowFitness))
    }

    @MainActor
    @Test("2 台の SharedCoordinateSpace をつないで変換行列を作れる")
    func endToEnd() async throws {
        let reference = SharedCoordinateSpace(role: .reference)
        let follower = SharedCoordinateSpace(role: .follower(referencePeer: "host"))
        reference.send = { data, _ in follower.receive(data, from: "host") }
        follower.send = { data, _ in reference.receive(data, from: "guest") }

        // 部屋を 1.5m 四方のパッチに分けて、それぞれの端末のメッシュとして登録する
        let room = SyntheticRoom.make()
        func patches(_ cloud: PointCloud, transform: simd_float4x4) -> [MeshPatch] {
            var groups: [SIMD2<Int>: [SurfacePoint]] = [:]
            for p in cloud.points {
                groups[SIMD2(Int(p.position.x / 1.5), Int(p.position.z / 1.5)), default: []].append(p)
            }
            let anchorFromOrigin = transform.rigidInverse
            return groups.values.map { points in
                MeshPatch(
                    id: UUID(), originFromAnchor: transform,
                    localPoints: points.map {
                        SurfacePoint(position: anchorFromOrigin.transformPoint($0.position), normal: anchorFromOrigin.transformDirection($0.normal))
                    })
            }
        }
        let anchorPose = simd_float4x4(yaw: 0.3, translation: SIMD3(0.5, 0, 0.2))
        for patch in patches(SyntheticRoom.addNoise(room, sigma: 0.01, seed: 10), transform: anchorPose) {
            reference.updateLocalMesh(patch)
        }
        let localRoom = SyntheticRoom.addNoise(room.transformed(by: SyntheticRoom.truth.rigidInverse), sigma: 0.01, seed: 11)
        for patch in patches(localRoom, transform: anchorPose) {
            follower.updateLocalMesh(patch)
        }

        reference.sendFullSync()
        await reference.waitForPendingMessages()
        await follower.waitForPendingMessages()
        #expect(follower.remoteMaps["host"]?.patches.count == reference.localMap.patches.count)

        let decision = await follower.alignNow()
        #expect(decision == .initialized)
        #expect(follower.status == .tracking)
        let estimate = try #require(follower.estimatedReferenceFromLocal)
        let error = assertClose(estimate, SyntheticRoom.truth, cloud: localRoom, tolerance: 0.03)
        #expect(error.displacement < 0.03, "displacement \(error.displacement)")

        // 共有座標の点を自端末へ戻すと、正解の位置になる
        let sharedPoint = SIMD3<Float>(2, 1, 2)
        let local = try #require(follower.convertToLocal(point: sharedPoint))
        #expect(simd_distance(local, SyntheticRoom.truth.rigidInverse.transformPoint(sharedPoint)) < 0.04)

        // 2 回目は推定値からの補正になり、小さな更新として混ぜられる
        let second = await follower.alignNow()
        #expect(second == .fused)

        // 基準端末のメッシュが 4cm 補正された（ARKit のマップ更新を模擬）→ 推定値は追従するが、表示はゆっくり動く
        let correction = simd_float4x4(yaw: 0, translation: SIMD3(0.04, 0, 0))
        for patch in reference.localMap.patches.values {
            var moved = patch
            moved.originFromAnchor = correction * patch.originFromAnchor
            reference.updateLocalMesh(moved)
        }
        reference.flushOutgoing()
        await reference.waitForPendingMessages()
        await follower.waitForPendingMessages()
        for _ in 0..<6 { await follower.alignNow() }
        let corrected = try #require(follower.estimatedReferenceFromLocal)
        let expected = correction * SyntheticRoom.truth
        #expect(PoseDifference.maximumDisplacement(from: corrected, to: expected, at: localRoom.probePoints) < 0.02)

        let probe = SIMD3<Float>(2, 1, 2)
        var previous = follower.presentedReferenceFromLocal.transformPoint(probe)
        let dt = 1.0 / 90
        follower.presentationPivot = probe
        for _ in 0..<(90 * 5) {
            follower.advancePresentation(deltaTime: dt)
            let current = follower.presentedReferenceFromLocal.transformPoint(probe)
            #expect(simd_distance(current, previous) <= follower.configuration.smoothing.maximumLinearSpeed * Float(dt) + 1e-4)
            previous = current
        }
        #expect(simd_distance(previous, corrected.transformPoint(probe)) < 0.005)
    }
}
