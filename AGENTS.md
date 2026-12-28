# 项目构建约定

- 默认由用户在 AURIX Development Studio 中自行编译和烧录。修改源码后，除非用户明确要求，不生成烧录固件。
- 用户要求编译时，使用对应工程的标准构建目录，避免复制工程或额外保存带版本号的 HEX、ELF 和发布包。
- 测试产生的临时文件在验证后清理，保留源码、工程配置、原理图和用户已有的工具。
- 每次更新 SkyVision 或内置模型后，完成打包和自检，直接更新唯一入口 `tools/SkyVision.exe`。不要在 dist 或版本子目录另存程序。图片和训练库继续使用 tools/sky_vision/captures 及 tools/sky_vision/datasets。
