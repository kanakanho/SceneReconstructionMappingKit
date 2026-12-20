//
//  TransformMath.swift
//  SceneReconstructionMappingKit
//

import simd

// MARK: - simd_float4x4 helpers

extension simd_float4x4 {
    /// 回転と並進から剛体変換を作る（列ベクトル規約: `p' = R * p + t`）
    public init(rotation: simd_quatf, translation: SIMD3<Float>) {
        let r = simd_float3x3(rotation)
        self.init(
            columns: (
                SIMD4<Float>(r.columns.0, 0),
                SIMD4<Float>(r.columns.1, 0),
                SIMD4<Float>(r.columns.2, 0),
                SIMD4<Float>(translation, 1)
            ))
    }

    /// 重力軸 (+Y) まわりの回転 `yaw` (rad) と並進から剛体変換を作る
    public init(yaw: Float, translation: SIMD3<Float>) {
        self.init(rotation: simd_quatf(angle: yaw, axis: SIMD3<Float>(0, 1, 0)), translation: translation)
    }

    /// 並進成分
    public var translation: SIMD3<Float> {
        get { SIMD3<Float>(columns.3.x, columns.3.y, columns.3.z) }
        set { columns.3 = SIMD4<Float>(newValue, 1) }
    }

    /// 回転成分（3x3）
    public var rotationMatrix: simd_float3x3 {
        simd_float3x3(
            columns: (
                SIMD3<Float>(columns.0.x, columns.0.y, columns.0.z),
                SIMD3<Float>(columns.1.x, columns.1.y, columns.1.z),
                SIMD3<Float>(columns.2.x, columns.2.y, columns.2.z)
            ))
    }

    /// 回転成分（クォータニオン）
    public var rotation: simd_quatf { simd_normalize(simd_quatf(rotationMatrix)) }

    /// +Y 軸まわりの回転角 (rad)。`init(yaw:translation:)` の逆
    public var yaw: Float { atan2(-columns.0.z, columns.0.x) }

    /// 点を変換する
    @inlinable
    public func transformPoint(_ p: SIMD3<Float>) -> SIMD3<Float> {
        let v = self * SIMD4<Float>(p, 1)
        return SIMD3<Float>(v.x, v.y, v.z)
    }

    /// 方向ベクトルを変換する（並進を無視）
    @inlinable
    public func transformDirection(_ d: SIMD3<Float>) -> SIMD3<Float> {
        let v = self * SIMD4<Float>(d, 0)
        return SIMD3<Float>(v.x, v.y, v.z)
    }

    /// 剛体変換としての逆行列（数値的に `simd_inverse` より安定）
    public var rigidInverse: simd_float4x4 {
        let rt = rotationMatrix.transpose
        let t = rt * translation
        return simd_float4x4(
            columns: (
                SIMD4<Float>(rt.columns.0, 0),
                SIMD4<Float>(rt.columns.1, 0),
                SIMD4<Float>(rt.columns.2, 0),
                SIMD4<Float>(-t, 1)
            ))
    }

    /// 回転部分を正規直交化し直した行列（誤差の蓄積を除く）
    var orthonormalized: simd_float4x4 {
        simd_float4x4(rotation: rotation, translation: translation)
    }

    /// 回転を重力軸まわりの成分だけに射影した行列
    var gravityAligned: simd_float4x4 {
        simd_float4x4(yaw: yaw, translation: translation)
    }
}

// MARK: - 2 つの姿勢の差

/// 2 つの剛体変換の差
public struct PoseDifference: Sendable, Equatable {
    /// 基準点 `pivot` の写り先の距離 (m)
    public var displacement: Float
    /// 回転の差 (rad)
    public var angle: Float

    /// 2 つの変換 `a`・`b` が `pivot` をどれだけ違う場所へ写すか
    public init(from a: simd_float4x4, to b: simd_float4x4, pivot: SIMD3<Float>) {
        displacement = simd_distance(a.transformPoint(pivot), b.transformPoint(pivot))
        angle = rotationAngle(from: a.rotation, to: b.rotation)
    }

    /// 2 つの変換が点群 `points` を写したときの最大のずれ (m)
    public static func maximumDisplacement(
        from a: simd_float4x4, to b: simd_float4x4, at points: [SIMD3<Float>]
    ) -> Float {
        points.reduce(0) { max($0, simd_distance(a.transformPoint($1), b.transformPoint($1))) }
    }
}

/// 2 つの回転の差の角度 (rad, 0...π)
func rotationAngle(from a: simd_quatf, to b: simd_quatf) -> Float {
    let d = min(1, abs(simd_dot(a.vector, b.vector)))
    return 2 * acos(d)
}

/// 基準点 `pivot` を中心に 2 つの姿勢を補間する。
///
/// 原点まわりで回転を補間すると、原点から遠い場所ほど大きく弧を描いて動いてしまう。
/// `pivot`（ユーザーの周囲など）の写り先を線形補間し、回転は slerp することで、注目している場所のコンテンツがまっすぐ動く。
func interpolatePose(
    _ a: simd_float4x4, _ b: simd_float4x4, fraction: Float, pivot: SIMD3<Float>
) -> simd_float4x4 {
    let qa = a.rotation
    var qb = b.rotation
    if simd_dot(qa.vector, qb.vector) < 0 { qb = simd_quatf(vector: -qb.vector) }
    let q = simd_slerp(qa, qb, fraction)
    let pa = a.transformPoint(pivot)
    let pb = b.transformPoint(pivot)
    let p = pa + (pb - pa) * fraction
    return simd_float4x4(rotation: q, translation: p - simd_act(q, pivot))
}

// MARK: - Double

extension simd_double4x4 {
    init(_ m: simd_float4x4) {
        self.init(
            columns: (
                SIMD4<Double>(m.columns.0), SIMD4<Double>(m.columns.1),
                SIMD4<Double>(m.columns.2), SIMD4<Double>(m.columns.3)
            ))
    }
}

extension simd_float4x4 {
    /// 16 要素の列優先配列
    var columnMajorArray: [Float] {
        [
            columns.0.x, columns.0.y, columns.0.z, columns.0.w,
            columns.1.x, columns.1.y, columns.1.z, columns.1.w,
            columns.2.x, columns.2.y, columns.2.z, columns.2.w,
            columns.3.x, columns.3.y, columns.3.z, columns.3.w,
        ]
    }

    init?(columnMajorArray a: [Float]) {
        guard a.count == 16 else { return nil }
        self.init(
            columns: (
                SIMD4<Float>(a[0], a[1], a[2], a[3]),
                SIMD4<Float>(a[4], a[5], a[6], a[7]),
                SIMD4<Float>(a[8], a[9], a[10], a[11]),
                SIMD4<Float>(a[12], a[13], a[14], a[15])
            ))
    }
}
