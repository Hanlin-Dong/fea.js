/*
 * SPDX-License-Identifier: MIT OR Apache-2.0
 *
 * fea.js 插件 C ABI v1 —— 与 crates/feajs-plugin-abi/src/lib.rs 逐字段一致。
 *
 * 用法（原生动态库插件）：
 *   1. 编译为 cdylib（Windows: .dll / Linux: .so / macOS: .dylib）。
 *   2. 导出入口符号：
 *        FEAJS_EXPORT const FeajsPluginV1 *feajs_plugin_entry(void);
 *      返回指向插件内静态只读 FeajsPluginV1 的指针。
 *   3. 宿主先读取并校验公共前缀头 FeajsAbiHeader（abi_version == FEAJS_PLUGIN_ABI_VERSION
 *      且 size >= sizeof(FeajsPluginV1)），通过后才读取完整描述表并调用 init(&host_api)；
 *      插件在 init 中调用 host_api->register_uniaxial(...) 登记全部单轴材料（init 内同样先
 *      校验 FeajsHostApi 的公共前缀）。init 失败（返回非 0 或登记失败）时宿主会调用
 *      shutdown（若提供）再卸载。
 *   4. 材料是插件拥有的不透明句柄（void *）：create / clone 产生新句柄，destroy 释放。
 *
 * WASM 插件（M6-03）导出名与 op 常量见本文件末尾；本文件只声明 C ABI v1 原生接口。
 * 线程安全：单句柄不得跨线程并发调用；不同句柄可并发；插件不得让 panic 跨过 extern "C"。
 */

#ifndef FEAJS_PLUGIN_H
#define FEAJS_PLUGIN_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 动态库导出宏：插件实现 feajs_plugin_entry 时使用。 */
#if defined(_WIN32)
#  define FEAJS_EXPORT __declspec(dllexport)
#elif defined(__GNUC__) || defined(__clang__)
#  define FEAJS_EXPORT __attribute__((visibility("default")))
#else
#  define FEAJS_EXPORT
#endif

#define FEAJS_PLUGIN_ABI_VERSION 1u

/* 状态码 */
#define FEAJS_OK  0
#define FEAJS_ERR 1

/* 原生动态库入口符号名（nul 终止字符串）。 */
#define FEAJS_PLUGIN_ENTRY_SYMBOL "feajs_plugin_entry"

/* 公共 ABI 表前缀头：FeajsUniaxialVtable / FeajsHostApi / FeajsPluginV1 的前两个字段布局相同。
 * 宿主与插件 init 必须先只读取该前缀，校验 abi_version == FEAJS_PLUGIN_ABI_VERSION 且
 * size >= sizeof(完整结构)，通过后才读取/复制完整表（短表只读前缀即拒绝，避免越界读取）。 */
typedef struct FeajsAbiHeader {
    uint32_t abi_version; /* 必须 == FEAJS_PLUGIN_ABI_VERSION */
    size_t   size;        /* 必须 >= 对应完整表的 sizeof */
} FeajsAbiHeader;

/* UTF-8 字符串视图（不要求 nul 终止；len == 0 时 ptr 可为 NULL）。 */
typedef struct FeajsStr {
    const uint8_t *ptr;
    size_t len;
} FeajsStr;

/*
 * 单轴材料 vtable（C ABI v1）。插件提供静态只读实例；全部函数指针必须非 NULL。
 * 返回 int32_t 的函数：FEAJS_OK（0）成功，非 0 失败。
 * 句柄为 NULL 时：destroy 为 no-op；strain/stress/tangent/initial_tangent 返回 0.0；
 * 其余函数返回 FEAJS_ERR。
 * create / clone 失败返回 NULL（宿主报错）。
 */
typedef struct FeajsUniaxialVtable {
    uint32_t abi_version; /* 必须 == FEAJS_PLUGIN_ABI_VERSION */
    size_t   size;        /* 必须 >= sizeof(FeajsUniaxialVtable) */
    FeajsStr (*type_name)(void);
    void *(*create)(void);
    void (*destroy)(void *handle);
    void *(*clone)(const void *handle);
    int32_t (*set_trial_strain)(void *handle, double strain, double rate);
    double (*strain)(const void *handle);
    double (*stress)(const void *handle);
    double (*tangent)(const void *handle);
    double (*initial_tangent)(const void *handle);
    int32_t (*commit_state)(void *handle);
    int32_t (*revert_to_last_commit)(void *handle);
    int32_t (*revert_to_start)(void *handle);
} FeajsUniaxialVtable;

/* 宿主提供给插件的 API 表（仅在 init 调用期间有效，插件不得保存指针）。 */
typedef struct FeajsHostApi {
    uint32_t abi_version; /* 必须 == FEAJS_PLUGIN_ABI_VERSION */
    size_t   size;        /* 必须 >= sizeof(FeajsHostApi) */
    void    *host_ctx;    /* 宿主不透明上下文，原样回传给回调 */
    int32_t (*register_uniaxial)(void *host_ctx, FeajsStr name,
                                 const FeajsUniaxialVtable *vtable, void *user);
    void (*log)(void *host_ctx, uint32_t level, FeajsStr msg);
} FeajsHostApi;

/* 插件描述表（入口返回指向静态只读实例的指针）。 */
typedef struct FeajsPluginV1 {
    uint32_t abi_version; /* 必须 == FEAJS_PLUGIN_ABI_VERSION */
    size_t   size;        /* 必须 >= sizeof(FeajsPluginV1) */
    FeajsStr name;        /* 插件名，如 "my-damper"（静态 UTF-8） */
    int32_t (*init)(const FeajsHostApi *host); /* 登记材料；返回 FEAJS_OK 成功 */
    void (*shutdown)(void);                    /* 可选；卸载前调用 */
} FeajsPluginV1;

/* 原生动态库入口。 */
FEAJS_EXPORT const FeajsPluginV1 *feajs_plugin_entry(void);

/*
 * ---------------------------------------------------------------------------
 * WASM 插件 ABI（M6-03 运行时；`#[feajs_plugin]` 宏在 target_arch = "wasm32" 下生成）
 * ---------------------------------------------------------------------------
 * 导出函数（均为 C ABI，线性内存由 wasm 运行时管理，宿主经 JS 胶水调用）：
 *
 *   uint32_t feajs_abi_version(void);            // == FEAJS_PLUGIN_ABI_VERSION
 *   const uint8_t *feajs_material_name_ptr(void); // 材料名 UTF-8 静态字节指针
 *   size_t feajs_material_name_len(void);         // 材料名字节长度
 *   void *feajs_create(void);                     // 新句柄（零状态）
 *   void *feajs_clone(const void *handle);        // 克隆句柄（失败 NULL）
 *   void feajs_destroy(void *handle);             // 释放句柄（NULL 安全）
 *   double *feajs_out_ptr(void);                  // 静态可写 f64 输出单元（M6-03；feajs_call 的 out）
 *   int32_t feajs_call(void *handle, uint32_t op, double arg0, double arg1, double *out);
 *
 * feajs_call 的 op（out 仅对取值类 op 必需，传 NULL 返回 FEAJS_ERR）：
 *   JS 宿主用 feajs_out_ptr() 取可写 f64 地址作为 out，调用后重新取 wasm 线性内存
 *   （memory.buffer）以 DataView 小端读取，避免 memory.grow 使旧视图失效。
 */
#define FEAJS_WASM_OP_SET_TRIAL_STRAIN 1u /* arg0 = strain, arg1 = rate; out 忽略 */
#define FEAJS_WASM_OP_STRESS           2u /* *out = stress() */
#define FEAJS_WASM_OP_TANGENT          3u /* *out = tangent() */
#define FEAJS_WASM_OP_COMMIT           4u /* commit_state(); out 忽略 */
#define FEAJS_WASM_OP_REVERT           5u /* revert_to_last_commit(); out 忽略 */
#define FEAJS_WASM_OP_STRAIN           6u /* *out = strain() */
#define FEAJS_WASM_OP_INITIAL_TANGENT  7u /* *out = initial_tangent() */
#define FEAJS_WASM_OP_REVERT_TO_START  8u /* revert_to_start(); out 忽略 */
#define FEAJS_WASM_OP_CLONE            9u /* 保留；feajs_call 收到返回 FEAJS_ERR，请用 feajs_clone */

#define FEAJS_WASM_EXPORT_ABI_VERSION       "feajs_abi_version"
#define FEAJS_WASM_EXPORT_MATERIAL_NAME_PTR "feajs_material_name_ptr"
#define FEAJS_WASM_EXPORT_MATERIAL_NAME_LEN "feajs_material_name_len"
#define FEAJS_WASM_EXPORT_CREATE            "feajs_create"
#define FEAJS_WASM_EXPORT_CALL              "feajs_call"
#define FEAJS_WASM_EXPORT_CLONE             "feajs_clone"
#define FEAJS_WASM_EXPORT_DESTROY           "feajs_destroy"
#define FEAJS_WASM_EXPORT_OUT_PTR           "feajs_out_ptr"

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* FEAJS_PLUGIN_H */
