//
//  SymmetricSolver.swift
//  SceneReconstructionMappingKit
//

/// 小さな対称行列（n ≤ 6）の固有値分解と、拘束の弱い方向を除いた連立方程式の解。
///
/// ICP の正規方程式は、床だけしか見えていない（水平方向の並進が決まらない）などの状況で退化する。
/// 固有値の小さい方向を更新しないことで、決まらない成分が勝手に流れていくのを防ぐ。
struct SymmetricSolver {
    let n: Int
    /// 固有値（降順）
    private(set) var eigenvalues: [Double] = []
    /// 固有ベクトル。`eigenvectors[k]` が `eigenvalues[k]` に対応する
    private(set) var eigenvectors: [[Double]] = []

    /// - Parameter matrix: 行優先の n×n 対称行列
    init(matrix: [Double], n: Int) {
        self.n = n
        var a = matrix
        var v = [Double](repeating: 0, count: n * n)
        for i in 0..<n { v[i * n + i] = 1 }

        // 巡回 Jacobi 法
        for _ in 0..<50 {
            var off = 0.0
            for p in 0..<n { for q in (p + 1)..<n { off += a[p * n + q] * a[p * n + q] } }
            if off < 1e-22 { break }
            for p in 0..<n {
                for q in (p + 1)..<n {
                    let apq = a[p * n + q]
                    guard abs(apq) > 1e-300 else { continue }
                    let theta = (a[q * n + q] - a[p * n + p]) / (2 * apq)
                    let t = (theta >= 0 ? 1.0 : -1.0) / (abs(theta) + (theta * theta + 1).squareRoot())
                    let c = 1 / (t * t + 1).squareRoot()
                    let s = t * c
                    for k in 0..<n {
                        let akp = a[k * n + p]
                        let akq = a[k * n + q]
                        a[k * n + p] = c * akp - s * akq
                        a[k * n + q] = s * akp + c * akq
                    }
                    for k in 0..<n {
                        let apk = a[p * n + k]
                        let aqk = a[q * n + k]
                        a[p * n + k] = c * apk - s * aqk
                        a[q * n + k] = s * apk + c * aqk
                    }
                    for k in 0..<n {
                        let vkp = v[k * n + p]
                        let vkq = v[k * n + q]
                        v[k * n + p] = c * vkp - s * vkq
                        v[k * n + q] = s * vkp + c * vkq
                    }
                }
            }
        }
        let order = (0..<n).sorted { a[$0 * n + $0] > a[$1 * n + $1] }
        eigenvalues = order.map { a[$0 * n + $0] }
        eigenvectors = order.map { k in (0..<n).map { v[$0 * n + k] } }
    }

    /// 最小固有値 / 最大固有値
    var conditionRatio: Double {
        guard let maxValue = eigenvalues.first, maxValue > 0, let minValue = eigenvalues.last else { return 0 }
        return max(0, minValue) / maxValue
    }

    /// `A x = b` を、固有値が `relativeThreshold * 最大固有値` 未満の方向を 0 にして解く
    func solve(_ b: [Double], relativeThreshold: Double) -> (x: [Double], droppedDirections: Int) {
        var x = [Double](repeating: 0, count: n)
        guard let maxValue = eigenvalues.first, maxValue > 0 else { return (x, n) }
        var dropped = 0
        for k in 0..<n {
            let lambda = eigenvalues[k]
            guard lambda > relativeThreshold * maxValue else {
                dropped += 1
                continue
            }
            let vk = eigenvectors[k]
            var dot = 0.0
            for i in 0..<n { dot += vk[i] * b[i] }
            let scale = dot / lambda
            for i in 0..<n { x[i] += scale * vk[i] }
        }
        return (x, dropped)
    }
}
