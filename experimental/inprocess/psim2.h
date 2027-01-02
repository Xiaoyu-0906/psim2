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
/* 0 strict, 1 allows overlap, 2 safe live reentry, 3 safe reentry
 * with one optional circuit while a destination is unreachable. */
const char* psim2_publish_network_policy(const char* path, const char* mapping, long long base,
                                        int preview, int migrate, double limit, int detailed, int construction,
                                        const char** result) PSIM2_NOEXCEPT;
/* Detail flags: 1 physical rows, 2 journey rows. Only policies 2 and 3
 * may omit journey rows. The policy entry point always includes them. */
const char* psim2_publish_network_flags(const char* path, const char* mapping, long long base,
                                       int preview, int migrate, double limit, int details, int construction,
                                       const char** result) PSIM2_NOEXCEPT;
/* Owner thread. Returns a borrowed JSON string, as for publication. */
const char* psim2_road_work_state(int roads, const char** result) PSIM2_NOEXCEPT;
/* Flags: 1 stable road keys, 2 last access check diagnostics. */
const char* psim2_road_work_state_ex(int flags, const char** result) PSIM2_NOEXCEPT;
/* One boundary, one expected revision, independent ordered receipts.
 * Times are simulation milliseconds. Negative one means now or the
 * default position. Arrays and input strings are borrowed for this call.
 * DRIVE obtains a path at departure. BUS and TRAIN follow explicit edges
 * and timed stops. RIDE requires two stops and a line. WALK uses sidewalks. */
enum psim2_trip_kind {
    PSIM2_DRIVE = 1, PSIM2_WALK = 2, PSIM2_RIDE = 3, PSIM2_BUS = 4, PSIM2_TRAIN = 5
};
typedef struct psim2_trip {
    int kind;
    const char *id, *type, *origin, *destination, *line;
    int64_t depart_ms, dwell_ms;
    double origin_pos, destination_pos;
    size_t edge_count, stop_count;
    const char* const* edges;
    const char* const* stops;
    /* NULL selects best lane and average speed. Accept SUMO departure
     * keywords or a lane index / speed in m/s. Vehicle rows only. */
    const char *depart_lane, *depart_speed;
} psim2_trip;
const char* psim2_submit_trips(long long base, size_t count, const psim2_trip* trips,
                               const char** result) PSIM2_NOEXCEPT;
/* 1..4096 current road queries, using an explicit mean driver profile.
 * DRIVE uses origin/destination. BUS uses ordered stop IDs and optional
 * depots. No vehicle, departure event or reservation is created. */
const char* psim2_plan_routes(long long base, size_t count, const psim2_trip* trips,
                             const char** result) PSIM2_NOEXCEPT;
/* flags: 1 routes, 2 future demand, 4 completed actors, 8 driving
 * context, 16 lights and rail. The returned JSON includes time, revision and epoch. */
const char* psim2_mobility_frame(int flags, const char** result) PSIM2_NOEXCEPT;
/* Select up to 65536 slots at the supplied frame boundary, in request
 * order. Flags: 1 routes, 8 context, 16 infrastructure. Empty slot lists
 * are valid, e.g. for a signal-only query. No index survives a rewind. */
const char* psim2_mobility_details(int64_t time_ms, long long revision, uint64_t epoch, int flags,
                                    size_t vehicle_count, const int* vehicles, size_t person_count,
                                    const int* people, const char** result) PSIM2_NOEXCEPT;
const char* psim2_mobility_clock(int64_t* time_ms, long long* revision, uint64_t* epoch) PSIM2_NOEXCEPT;
/* Pass zero/zero initially. For continuation pass the prior latest and epoch. */
const char* psim2_transfer_events(uint64_t after, uint64_t epoch, const char** result) PSIM2_NOEXCEPT;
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
