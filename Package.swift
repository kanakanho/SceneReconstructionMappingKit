// swift-tools-version: 6.2

import PackageDescription

let package = Package(
    name: "SceneReconstructionMappingKit",
    platforms: [
        .visionOS(.v26),
        // 位置合わせのロジックを macOS 上の `swift test` で検証するため
        .macOS(.v26),
    ],
    products: [
        // 位置合わせ・メッシュ同期・座標変換（RealityKit に依存しない）
        .library(
            name: "SceneReconstructionMappingKit",
            targets: ["SceneReconstructionMappingKit"]
        ),
        // 共有コンテンツの親エンティティに変換を毎フレーム適用する RealityKit 用の追加部分
        .library(
            name: "SceneReconstructionMappingKitRealityKit",
            targets: ["SceneReconstructionMappingKitRealityKit"]
        ),
    ],
    targets: [
        .target(name: "SceneReconstructionMappingKit"),
        .target(
            name: "SceneReconstructionMappingKitRealityKit",
            dependencies: ["SceneReconstructionMappingKit"]
        ),
        .testTarget(
            name: "SceneReconstructionMappingKitTests",
            dependencies: ["SceneReconstructionMappingKit"]
        ),
    ]
)
