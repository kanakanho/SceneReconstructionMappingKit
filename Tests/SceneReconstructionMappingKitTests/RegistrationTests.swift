import Foundation
import Testing
import simd

@testable import SceneReconstructionMappingKit

@Suite("位置合わせ")
struct RegistrationTests {
    let room = SyntheticRoom.make()

    /// 自端末から見た部屋（正解変換の逆で写し、ノイズを加える）
    func localView(of cloud: PointCloud, seed: UInt64 = 1) -> PointCloud {
        SyntheticRoom.addNoise(cloud.transformed(by: SyntheticRoom.truth.rigidInverse), sigma: 0.01, seed: seed)
    }

    @Test("初期値なしの大域探索で変換を復元できる")
    func globalAlignment() throws {
        let reference = SyntheticRoom.addNoise(room, sigma: 0.01, seed: 2)
        let local = localView(of: room)
        let result = try #require(SceneRegistration.align(local: local, reference: reference))
        let error = assertClose(result.referenceFromLocal, SyntheticRoom.truth, cloud: local, tolerance: 0.03)
        #expect(result.method == .global)
        #expect(error.displacement < 0.03, "displacement \(error.displacement)")
        #expect(error.angle < 1 * .pi / 180, "angle \(error.angle)")
        #expect(result.quality.fitness > 0.7)
        #expect(!result.isAmbiguous, "confidence \(result.confidence)")
    }

    @Test("部分的にしか重ならないメッシュでも合わせられる")
    func partialOverlap() throws {
        // 基準端末は部屋の左 2/3、自端末は右 2/3 だけを見ている
        let reference = PointCloud(points: room.points.filter { $0.position.x < 4.2 })
        let localPart = PointCloud(points: room.points.filter { $0.position.x > 1.8 })
        let local = localView(of: localPart, seed: 3)
        let result = try #require(SceneRegistration.align(local: local, reference: SyntheticRoom.addNoise(reference, sigma: 0.01, seed: 4)))
        let error = assertClose(result.referenceFromLocal, SyntheticRoom.truth, cloud: local, tolerance: 0.03)
        #expect(error.displacement < 0.04, "displacement \(error.displacement)")
        #expect(error.angle < 1.5 * .pi / 180, "angle \(error.angle)")
    }

    @Test("ずれた初期値から ICP で詰められる")
    func refinement() throws {
        let reference = SyntheticRoom.addNoise(room, sigma: 0.01, seed: 5)
        let local = localView(of: room, seed: 6)
        let guess = simd_float4x4(yaw: 4 * .pi / 180, translation: SIMD3(0.12, 0.05, -0.08)) * SyntheticRoom.truth
        let result = try #require(SceneRegistration.align(local: local, reference: reference, initialGuess: guess))
        let error = assertClose(result.referenceFromLocal, SyntheticRoom.truth, cloud: local, tolerance: 0.02)
        #expect(result.method == .refinement)
        #expect(error.displacement < 0.02, "displacement \(error.displacement)")
        #expect(result.quality.rmse < 0.02)
    }

    @Test("6 自由度でも合わせられる")
    func fullDegreesOfFreedom() throws {
        let tilt = simd_float4x4(rotation: simd_quatf(angle: 0.02, axis: simd_normalize(SIMD3(1, 0, 1))), translation: .zero)
        let truth = tilt * SyntheticRoom.truth
        let local = SyntheticRoom.addNoise(room.transformed(by: truth.rigidInverse), sigma: 0.005, seed: 7)
        var configuration = RegistrationConfiguration()
        configuration.icp.degreesOfFreedom = .full
        let guess = simd_float4x4(yaw: 2 * .pi / 180, translation: SIMD3(0.05, 0, 0.05)) * SyntheticRoom.truth
        let result = try #require(SceneRegistration.align(local: local, reference: room, initialGuess: guess, configuration: configuration))
        let error = assertClose(result.referenceFromLocal, truth, cloud: local, tolerance: 0.02)
        #expect(error.displacement < 0.02, "displacement \(error.displacement)")
    }

    @Test("床しか見えないときは退化として報告し、水平方向を動かさない")
    func degenerateFloorOnly() throws {
        let floor = PointCloud(points: room.points.filter { $0.normal.y > 0.9 && $0.position.y < 0.01 })
        let local = floor.transformed(by: SyntheticRoom.truth.rigidInverse)
        let guess = simd_float4x4(translation: SIMD3(0.1, 0.05, 0.1)) * SyntheticRoom.truth
        let result = try #require(SceneRegistration.align(local: local, reference: floor, initialGuess: guess))
        #expect(result.quality.isDegenerate)
        // 高さだけは床で決まる
        let corrected = result.referenceFromLocal.translation - guess.translation
        #expect(abs(corrected.y + 0.05) < 0.01)
        #expect(abs(corrected.x) < 0.01 && abs(corrected.z) < 0.01)
    }
}

extension simd_float4x4 {
    init(translation: SIMD3<Float>) {
        self = matrix_identity_float4x4
        columns.3 = SIMD4(translation, 1)
    }
}
