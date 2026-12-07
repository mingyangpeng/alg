OpenNI2.dll 来源说明

PCL 1.15.1 AllInOne 包不再随附 OpenNI2（third/PCL-1.15.1 下没有任何 OpenNI2.dll），
但 pcl_io.dll 对 OpenNI2.dll 的 30 个 oni* 符号是硬导入（dumpbin 实测 Delay Import
Directory 大小为 0），缺失时 pcl_io.dll 加载失败 → Shapely3DCore/Point3DAlg 整链失败。

因此本目录自带一份 OpenNI2.dll，来源为 OpenNI 官方 Redist（本机取自
D:/SDK/PCL-1.9.1/3rdParty/OpenNI2/Redist/OpenNI2.dll，2.2 版本，288 KB）。
它只硬依赖 KERNEL32.dll + MSVCR100.dll（VC++ 2010 运行时，目标机若缺需装对应 Redist）。

本项目源码不使用任何 OpenNI/OpenNI2 grabber；此 DLL 仅用于满足 pcl_io 的链接期/加载期
导入要求。CMake 的 collect_third_party_runtime_dlls 会把本目录下 DLL 拷到 output/。