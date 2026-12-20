//
//  GlobalAlignment.swift
//  SceneReconstructionMappingKit
//

import Foundation
import simd

/// 初期値なしの大域的な位置合わせの設定
public struct GlobalAlignmentConfiguration: Sendable {
    /// 壁の法線方向ヒストグラムのビン数（360° を分割）
    public var yawBinCount = 72
    /// 試すヨー角の候補数
    public var maximumYawCandidates = 4
    /// 床・天井などの高さの候補数
    public var maximumHeightCandidates = 2
    /// 水平面内の並進の投票に使う格子の幅 (m)
    public var gridCellSize: Float = 0.10
    /// 高さヒストグラムのビン幅 (m)
    public var heightBinSize: Float = 0.02
    /// ヨー角・高さの組ごとに試す水平並進の候補数
    public var maximumTranslationCandidates = 24
    /// 粗い ICP にかける候補数
    public var maximumRefinedCandidates = 10
    /// 候補の順位づけで、矛盾する点 1 つを一致する点いくつ分の減点とするか。
    /// 矛盾 = 相手のメッシュのすぐ近く（相手が観測済みの場所）に写るのに、対応する面がない点。
    /// 大きいほど「重なる範囲は広いが食い違う」取り違え（対称な部屋での 180° 反転など）を避けやすい
    public var conflictPenalty: Float = 5
    /// 壁の点がこれより少ないときは、ヨー角を `fallbackYawStep` 刻みで総当たりする
    public var minimumWallPoints = 60
    public var fallbackYawStep: Float = .pi / 12

    public init() {}
}

/// 重力方向がそろっている 2 つの点群について、ヨー角と並進の候補を探す。
///
/// 1. 壁（鉛直面）の法線方向のヒストグラムを相互相関してヨー角の候補を出す
/// 2. 上向き・下向きの面（床・机・天井）の高さヒストグラムを相互相関して高さの差を出す
/// 3. 壁の点を水平面の格子に落とし、同じ向きの壁のセル同士で並進を投票する
/// 4. 候補を粗い ICP で詰めて、「一致する点 − 矛盾する点 × 罰則」で順位をつける
enum GlobalAlignment {
    struct Candidate {
        var transform: simd_float4x4
        /// 一致 − 矛盾 × 罰則（`ICP.consistency`）
        var score: Float
    }

    static func search(
        source: PointCloud,
        target: RegistrationTarget,
        configuration c: GlobalAlignmentConfiguration,
        icp: ICPConfiguration
    ) -> [Candidate] {
        let targetCloud = target.cloud
        let yaws = yawCandidates(source: source, target: targetCloud, configuration: c)
        let heights = heightCandidates(source: source, target: targetCloud, configuration: c)

        // 床・天井はどの候補でも一致してしまうので、順位づけには使わない
        let informative = informativeSubset(source)
        let quickSource = informative.subsampled(maximumCount: 800).points
        let rankingSource = informative.subsampled(maximumCount: 2000).points
        let probes = source.probePoints

        var coarse: [(transform: simd_float4x4, score: Float)] = []
        for yaw in yaws {
            let rotated = source.transformed(by: simd_float4x4(yaw: yaw, translation: .zero))
            let shifts = horizontalShiftCandidates(source: rotated, target: targetCloud, configuration: c)
            for ty in heights {
                for shift in shifts {
                    let transform = simd_float4x4(yaw: yaw, translation: SIMD3<Float>(shift.x, ty, shift.y))
                    // ICP 前の候補は 10cm 程度ずれているので、距離を緩めて数える
                    let consistency = ICP.consistency(
                        source: quickSource, target: target, transform: transform,
                        inlierDistance: 0.2, nearDistance: 0.4, normalAgreement: 0.5)
                    coarse.append((transform, consistency.score(conflictPenalty: c.conflictPenalty)))
                }
            }
        }
        coarse.sort { $0.score > $1.score }

        // ほぼ同じ姿勢の候補は 1 つにまとめる
        var selected: [simd_float4x4] = []
        for candidate in coarse where selected.count < c.maximumRefinedCandidates {
            let isDuplicate = selected.contains {
                PoseDifference.maximumDisplacement(from: $0, to: candidate.transform, at: probes) < 0.2
            }
            if !isDuplicate { selected.append(candidate.transform) }
        }

        var coarseICP = icp
        coarseICP.correspondenceDistances = [0.35, 0.15, 0.08]
        coarseICP.iterationsPerStage = 10
        coarseICP.maximumSourcePoints = 1200
        coarseICP.evaluationDistance = 0.08

        var refined: [Candidate] = []
        for transform in selected {
            let result = ICP.align(source: source, target: target, initial: transform, configuration: coarseICP)
            let consistency = ICP.consistency(
                source: rankingSource, target: target, transform: result.transform,
                inlierDistance: coarseICP.evaluationDistance, normalAgreement: icp.normalAgreement)
            let candidate = Candidate(transform: result.transform, score: consistency.score(conflictPenalty: c.conflictPenalty))
            // ICP で同じ姿勢に収束したものはまとめる
            if let i = refined.firstIndex(where: {
                PoseDifference.maximumDisplacement(from: $0.transform, to: candidate.transform, at: probes) < 0.1
            }) {
                if candidate.score > refined[i].score { refined[i] = candidate }
            } else {
                refined.append(candidate)
            }
        }
        return refined.sorted { $0.score > $1.score }
    }

    /// 最も広い上向きの面（床）と下向きの面（天井）の点を除いた点群。
    /// これらは向きや水平位置の手がかりにならず、どの候補でも一致するため、候補の比較を鈍らせる
    static func informativeSubset(_ cloud: PointCloud, binSize: Float = 0.04) -> PointCloud {
        func dominantHeight(up: Bool) -> Int? {
            var bins: [Int: Int] = [:]
            for p in cloud.points where up ? p.normal.y > 0.85 : p.normal.y < -0.85 {
                bins[Int((p.position.y / binSize).rounded(.down)), default: 0] += 1
            }
            return bins.max { $0.value < $1.value }?.key
        }
        let floor = dominantHeight(up: true)
        let ceiling = dominantHeight(up: false)
        func isOn(_ bin: Int?, _ y: Float) -> Bool {
            guard let bin else { return false }
            return abs(Int((y / binSize).rounded(.down)) - bin) <= 1
        }
        let subset = cloud.points.filter { p in
            !((p.normal.y > 0.85 && isOn(floor, p.position.y)) || (p.normal.y < -0.85 && isOn(ceiling, p.position.y)))
        }
        return subset.count >= 100 ? PointCloud(points: subset) : cloud
    }

    // MARK: ヨー角

    static func yawCandidates(source: PointCloud, target: PointCloud, configuration c: GlobalAlignmentConfiguration) -> [Float] {
        let n = c.yawBinCount
        let (hs, ws) = yawHistogram(source, bins: n)
        let (ht, wt) = yawHistogram(target, bins: n)
        guard ws >= Float(c.minimumWallPoints), wt >= Float(c.minimumWallPoints) else {
            return stride(from: 0, to: 2 * Float.pi, by: c.fallbackYawStep).map { $0 }
        }
        // score[k]: ヨー角 k * binWidth で回すと、変換元のビン b が変換先のビン b - k に移る
        var score = [Float](repeating: 0, count: n)
        for k in 0..<n {
            var s: Float = 0
            for b in 0..<n { s += hs[b] * ht[(b - k + n) % n] }
            score[k] = s
        }
        let binWidth = 2 * Float.pi / Float(n)
        let peaks = circularPeaks(score, maximumCount: c.maximumYawCandidates, minimumRatio: 0.25)
        return peaks.map { k in
            let l = score[(k - 1 + n) % n]
            let m = score[k]
            let r = score[(k + 1) % n]
            let denominator = l - 2 * m + r
            let offset = abs(denominator) > 1e-9 ? 0.5 * (l - r) / denominator : 0
            return (Float(k) + offset) * binWidth
        }
    }

    /// 鉛直面の水平法線の向きのヒストグラム（循環ガウス平滑化つき）と総重み
    private static func yawHistogram(_ cloud: PointCloud, bins n: Int) -> ([Float], Float) {
        var h = [Float](repeating: 0, count: n)
        var total: Float = 0
        for p in cloud.points where abs(p.normal.y) < 0.35 {
            let horizontal = SIMD2<Float>(p.normal.x, p.normal.z)
            let w = simd_length(horizontal)
            var phi = atan2(horizontal.y, horizontal.x)
            if phi < 0 { phi += 2 * .pi }
            let b = min(n - 1, Int(phi / (2 * .pi) * Float(n)))
            h[b] += w
            total += 1
        }
        let kernel: [Float] = [0.25, 0.5, 1, 0.5, 0.25]
        var smoothed = [Float](repeating: 0, count: n)
        for b in 0..<n {
            for (i, k) in kernel.enumerated() { smoothed[b] += k * h[(b + i - 2 + n) % n] }
        }
        return (smoothed, total)
    }

    private static func circularPeaks(_ s: [Float], maximumCount: Int, minimumRatio: Float) -> [Int] {
        let n = s.count
        guard let maxValue = s.max(), maxValue > 0 else { return [0] }
        let peaks = (0..<n).filter { k in
            s[k] >= s[(k - 1 + n) % n] && s[k] > s[(k + 1) % n] && s[k] >= minimumRatio * maxValue
        }
        return Array(peaks.sorted { s[$0] > s[$1] }.prefix(maximumCount))
    }

    // MARK: 高さ

    static func heightCandidates(source: PointCloud, target: PointCloud, configuration c: GlobalAlignmentConfiguration) -> [Float] {
        let bin = c.heightBinSize
        func horizontal(_ cloud: PointCloud, up: Bool) -> [Float] {
            cloud.points.filter { up ? $0.normal.y > 0.85 : $0.normal.y < -0.85 }.map { $0.position.y }
        }
        let sUp = horizontal(source, up: true)
        let sDown = horizontal(source, up: false)
        let tUp = horizontal(target, up: true)
        let tDown = horizontal(target, up: false)
        guard sUp.count + sDown.count >= 20, tUp.count + tDown.count >= 20 else {
            return [target.centroid.y - source.centroid.y]
        }
        let all = sUp + sDown + tUp + tDown
        let lo = all.min()! - 4 * bin
        let hi = all.max()! + 4 * bin
        let count = Int((hi - lo) / bin) + 1
        func histogram(_ ys: [Float]) -> [Float] {
            var h = [Float](repeating: 0, count: count)
            for y in ys {
                let i = Int((y - lo) / bin)
                for (d, w) in [(-1, Float(0.5)), (0, 1), (1, 0.5)] where i + d >= 0 && i + d < count {
                    h[i + d] += w
                }
            }
            return h
        }
        let hsU = histogram(sUp)
        let hsD = histogram(sDown)
        let htU = histogram(tUp)
        let htD = histogram(tDown)
        // shift: 変換元のビン i が変換先のビン i + shift に移る
        var scores: [(shift: Int, score: Float)] = []
        for shift in -(count - 1)..<count {
            var s: Float = 0
            let start = max(0, -shift)
            let end = min(count, count - shift)
            if start < end {
                for i in start..<end { s += hsU[i] * htU[i + shift] + hsD[i] * htD[i + shift] }
            }
            scores.append((shift, s))
        }
        scores.sort { $0.score > $1.score }
        var result: [Int] = []
        let separation = Int((0.2 / bin).rounded())
        for s in scores where s.score > 0 {
            if result.allSatisfy({ abs($0 - s.shift) >= separation }) { result.append(s.shift) }
            if result.count >= c.maximumHeightCandidates { break }
        }
        if result.isEmpty { return [target.centroid.y - source.centroid.y] }
        return result.map { Float($0) * bin }
    }

    // MARK: 水平並進

    /// 回転済みの `source` を `target` に重ねる水平並進 (x, z) の候補
    static func horizontalShiftCandidates(
        source: PointCloud, target: PointCloud, configuration c: GlobalAlignmentConfiguration
    ) -> [SIMD2<Float>] {
        let cell = c.gridCellSize
        let directionBins = 8

        struct Cell: Hashable { var x: Int, z: Int, direction: Int }
        func cells(_ cloud: PointCloud) -> [Cell: Float] {
            var result: [Cell: Float] = [:]
            for p in cloud.points where abs(p.normal.y) < 0.35 {
                var phi = atan2(p.normal.z, p.normal.x)
                if phi < 0 { phi += 2 * .pi }
                let d = min(directionBins - 1, Int(phi / (2 * .pi) * Float(directionBins)))
                let key = Cell(
                    x: Int((p.position.x / cell).rounded(.down)),
                    z: Int((p.position.z / cell).rounded(.down)),
                    direction: d)
                result[key, default: 0] += 1
            }
            return result.mapValues { $0.squareRoot() }
        }
        let sCells = cells(source)
        let tCells = cells(target)
        guard !sCells.isEmpty, !tCells.isEmpty else {
            let d = target.centroid - source.centroid
            return [SIMD2<Float>(d.x, d.z)]
        }

        var tByDirection = [[(x: Int, z: Int, w: Float)]](repeating: [], count: directionBins)
        for (k, w) in tCells { tByDirection[k.direction].append((k.x, k.z, w)) }

        let sx = sCells.keys.map(\.x)
        let sz = sCells.keys.map(\.z)
        let tx = tCells.keys.map(\.x)
        let tz = tCells.keys.map(\.z)
        let minX = tx.min()! - sx.max()!
        let maxX = tx.max()! - sx.min()!
        let minZ = tz.min()! - sz.max()!
        let maxZ = tz.max()! - sz.min()!
        let width = maxX - minX + 1
        let depth = maxZ - minZ + 1
        var votes = [Float](repeating: 0, count: width * depth)

        for (s, ws) in sCells {
            for (offset, factor) in [(0, Float(1)), (-1, 0.5), (1, 0.5)] {
                let d = (s.direction + offset + directionBins) % directionBins
                for t in tByDirection[d] {
                    let ix = t.x - s.x - minX
                    let iz = t.z - s.z - minZ
                    votes[iz * width + ix] += factor * ws * t.w
                }
            }
        }

        // 3x3 の箱型平滑化
        var blurred = [Float](repeating: 0, count: votes.count)
        for z in 0..<depth {
            for x in 0..<width {
                var s: Float = 0
                for dz in -1...1 {
                    for dx in -1...1 {
                        let xx = x + dx
                        let zz = z + dz
                        if xx >= 0, xx < width, zz >= 0, zz < depth { s += votes[zz * width + xx] }
                    }
                }
                blurred[z * width + x] = s
            }
        }

        let order = blurred.indices.sorted { blurred[$0] > blurred[$1] }
        var picks: [(x: Int, z: Int)] = []
        let separation = max(2, Int((0.3 / cell).rounded()))
        for i in order {
            guard blurred[i] > 0 else { break }
            let p = (x: i % width, z: i / width)
            if picks.allSatisfy({ abs($0.x - p.x) >= separation || abs($0.z - p.z) >= separation }) {
                picks.append(p)
                if picks.count >= c.maximumTranslationCandidates { break }
            }
        }
        // セル添字の差に半セル分の偏りはない（両方とも floor）ので、そのまま幅を掛ける
        return picks.map { SIMD2<Float>(Float($0.x + minX) * cell, Float($0.z + minZ) * cell) }
    }
}
