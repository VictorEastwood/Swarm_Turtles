# MAVLink headers

上游：https://github.com/mavlink/c_library_v2

固定版本：`6b4243f0e54b42ddb1e65df7a3a5e8c99d15ec1f`。

`include/mavlink/v2.0/` 保存上游未经修改的根头文件及 `common`、`standard`、
`minimal` 方言。仅作为 ament 头文件包安装，没有运行节点，没有构建时网络下载。
驱动通过 `find_package(mavlink_headers REQUIRED)` 使用。

官方说明：https://mavlink.io/en/mavgen_c/

更新时从上游明确版本复制上述文件，保留头文件中的上游说明并更新本文件中的版本。
