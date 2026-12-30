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

const char* psim2_network_revision(long long* result) PSIM2_NOEXCEPT;
/* All updates return JSON receipts. Use a compiled .network file and
 * pass "" for no lane map. preview and migrate are zero or one.
 * limit is the maximum displacement in metres. */
const char* psim2_publish_network(const char* path, const char* mapping, long long base,
                                 int preview, int migrate, double limit,
                                 const char** result) PSIM2_NOEXCEPT;
const char* psim2_publish_network_ex(const char* path, const char* mapping, long long base,
                                    int preview, int migrate, double limit, int detailed,
                                    const char** result) PSIM2_NOEXCEPT;
const char* psim2_lane_limits(long long base, int preview, size_t count, const char* const* ids,
                             const double* speeds, const char** result) PSIM2_NOEXCEPT;
/* One comma-separated allow-list per lane, or the single word all or none. */
const char* psim2_lane_permissions(long long base, int preview, size_t count, const char* const* ids,
                                  const char* const* classes, const char** result) PSIM2_NOEXCEPT;
/* Release all tracked speed and permission changes on the selected lanes. */
const char* psim2_restore_lane_overrides(long long base, int preview, size_t count, const char* const* ids,
                                        const char** result) PSIM2_NOEXCEPT;

#ifdef __cplusplus
}
#endif
#undef PSIM2_NOEXCEPT
#endif
