#ifndef SHAPELY2DCORE_EXPORT_H
#define SHAPELY2DCORE_EXPORT_H

// Shapely2DCore 导出宏。开关宏 SHAPELY2DCORE_BUILD_DLL 由 setup_export_macro()
// 在编译本 DLL 时定义；消费方不定义，展开为 dllimport。

#if defined(_WIN32)
#  ifdef SHAPELY2DCORE_BUILD_DLL
#    define SHAPELY2DCORE_EXPORT __declspec(dllexport)
#  else
#    define SHAPELY2DCORE_EXPORT __declspec(dllimport)
#  endif
#else
#  define SHAPELY2DCORE_EXPORT __attribute__((visibility("default")))
#endif

#endif // SHAPELY2DCORE_EXPORT_H
