/* Experimental local C interface, shared with libsumo.py.
 *
 * Use one process and one owner thread per session. Do not fork an
 * active session or call back into the library during an exchange.
 * Return value: NULL on success, otherwise a thread-local error string.
 * A successful transport call can still report a command error in its
 * reply or a rejected edit in its receipt. Check the application status.
 * Copy all returned strings and byte buffers before the next call.
 * Never free the returned memory. Sizes on byte buffers exclude any
 * terminator. All input strings are NUL-terminated UTF-8.
 */
#ifndef PSIM2_INPROCESS_H
#define PSIM2_INPROCESS_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#define PSIM2_NOEXCEPT noexcept
#else
#define PSIM2_NOEXCEPT
#endif

/* args[0] is the compiled scene. Include --sumo-mode. No TCP port. */
const char* psim2_start(int count, const char* const* args) PSIM2_NOEXCEPT;
const char* psim2_finish(void) PSIM2_NOEXCEPT;

/* A TraCI message body excluding the four-byte TCP length prefix.
 * A failed native exchange requires closing the session. */
const char* psim2_exchange(const uint8_t* data, size_t length,
                           const uint8_t** result, size_t* size) PSIM2_NOEXCEPT;

/* Network order, no padding. Header: time in ms, network revision and
 * observer epoch (3 x u64), visible row count (u32). Each row contains
 * slot (u32), segment (u64), x, y, angle, speed, lane position (5 x f64),
 * vehicle, lane and type ID byte lengths (3 x u32), then the three strings
 * without terminators. See docs/INPROCESS.md for continuity rules. */
const char* psim2_vehicle_frame(const uint8_t** result, size_t* length) PSIM2_NOEXCEPT;
/* Optional borrowed array of four doubles in metres: xmin, ymin, xmax,
 * ymax. Closed bounds use the position reported by TraCI. NULL selects
 * the whole scene. The response has the same format as above. */
const char* psim2_vehicle_frame_ex(const double* bounds, const uint8_t** result,
                                 size_t* length) PSIM2_NOEXCEPT;
/* Current XY road geometry. Nonempty unique lane IDs keep request order.
 * A zero count selects every active local translation/reshape in ID order.
 * Network order: time ms, revision, epoch, last full publication revision
 * (4 x u64), lane count (u32). Each row contains ID byte length (u32),
 * UTF-8 ID bytes, lane length and width in metres (2 x f64), point count
 * (u32), then that many XY pairs (2 x f64). Copy before the next call. */
const char* psim2_lane_geometry(size_t count, const char* const* ids,
                                const uint8_t** result, size_t* length) PSIM2_NOEXCEPT;

const char* psim2_network_revision(long long* result) PSIM2_NOEXCEPT;
/* Optional one-slot preload. Reserve on the owner thread. The build
 * function alone may run on a worker, with the compiled .network file.
 * Replaced and closed tickets cannot publish results into a new session.
 * Drop can be called from a cancelled worker or its caller. Native
 * parsing is serialized. Dropping or replacing a ticket can stop its
 * in-progress read. Successful return alone does not imply publication. */
const char* psim2_reserve_network(uint64_t* ticket) PSIM2_NOEXCEPT;
const char* psim2_build_network(uint64_t ticket, const char* path) PSIM2_NOEXCEPT;
const char* psim2_drop_network(uint64_t ticket) PSIM2_NOEXCEPT;
/* Owner only. Release the current native draft and unpublished preview
 * without changing the graph, revision, simulation clock or XML cache. */
const char* psim2_discard_network_preparation(void) PSIM2_NOEXCEPT;
/* All updates return JSON receipts. Use a compiled .network file and
 * pass "" for no lane map. preview and migrate are zero or one.
 * limit is the maximum displacement in metres. */
const char* psim2_publish_network(const char* path, const char* mapping, long long base,
                                 int preview, int migrate, double limit,
                                 const char** result) PSIM2_NOEXCEPT;
const char* psim2_publish_network_ex(const char* path, const char* mapping, long long base,
                                    int preview, int migrate, double limit, int detailed,
                                    const char** result) PSIM2_NOEXCEPT;
/* construction=1 allows overlap and moves occupied lanes at this boundary.
 * The older entry points retain strict publication checks. */
const char* psim2_publish_network_policy(const char* path, const char* mapping, long long base,
                                        int preview, int migrate, double limit, int detailed, int construction,
                                        const char** result) PSIM2_NOEXCEPT;
const char* psim2_lane_limits(long long base, int preview, size_t count, const char* const* ids,
                             const double* speeds, const char** result) PSIM2_NOEXCEPT;
/* One comma-separated allow-list per lane, or the single word all or none. */
const char* psim2_lane_permissions(long long base, int preview, size_t count, const char* const* ids,
                                  const char* const* classes, const char** result) PSIM2_NOEXCEPT;
/* Identical index in all three arrays. Speed and access share a single revision. */
const char* psim2_lane_rules(long long base, int preview, size_t count, const char* const* ids,
                            const double* speeds, const char* const* classes,
                            const char** result) PSIM2_NOEXCEPT;
/* Absolute construction offsets in metres. xy contains count pairs
 * (x0, y0, x1, y1, ...). Zero restores the lane's original points. */
const char* psim2_lane_offsets(long long base, int preview, size_t count, const char* const* ids,
                              const double* xy, double limit, const char** result) PSIM2_NOEXCEPT;
/* One vertex count per lane. Zero restores the original curve.
 * sum(sizes) == points. xy holds points consecutive absolute XY pairs. */
const char* psim2_lane_shapes(long long base, int preview, size_t count, const char* const* ids,
                             const size_t* sizes, size_t points, const double* xy, double limit,
                             const char** result) PSIM2_NOEXCEPT;
/* Release all tracked speed and permission changes on the selected lanes. */
const char* psim2_restore_lane_overrides(long long base, int preview, size_t count, const char* const* ids,
                                        const char** result) PSIM2_NOEXCEPT;

#ifdef __cplusplus
}
#endif
#undef PSIM2_NOEXCEPT
#endif
