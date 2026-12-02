#ifndef SHAPELY3DCORE_EXPORT_H
#define SHAPELY3DCORE_EXPORT_H

// Shapely3DCore 导出宏。开关宏 SHAPELY3DCORE_BUILD_DLL 由 setup_export_macro()
// 在编译本 DLL 时定义；消费方不定义，展开为 dllimport。

#if defined(_WIN32)
#  ifdef SHAPELY3DCORE_BUILD_DLL
#    define SHAPELY3DCORE_EXPORT __declspec(dllexport)
#  else
#    define SHAPELY3DCORE_EXPORT __declspec(dllimport)
#  endif
#else
#  define SHAPELY3DCORE_EXPORT __attribute__((visibility("default")))
#endif

#endif // SHAPELY3DCORE_EXPORT_H
