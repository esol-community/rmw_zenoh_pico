/*
 * Copyright(C) 2024 eSOL Co., Ltd.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifndef RMW_ZENOH_PICO_EVENT_H
#define RMW_ZENOH_PICO_EVENT_H

#include <rmw/rmw.h>
#include <stdint.h>
#include <zenoh-pico.h>

#include <rmw_zenoh_pico/rmw_zenoh_pico_rosMessage.h>
#include <rmw_zenoh_pico/rmw_zenoh_pico_wait.h>

#if defined(__cplusplus)
extern "C"
{
#endif  // if defined(__cplusplus)

  // Note:
  // QoS event/matching support needs the optional graph cache
  // (-DRMW_ZENOH_PICO_GRAPH_CACHE=ON, see rmw_zenoh_pico_graph_cache.h);
  // without it no event is supported. Even with it, only the events a real
  // discovered-peer QoS comparison can drive are enabled: MESSAGE_LOST and
  // the INCOMPATIBLE_TYPE pair need per-sample/per-type-hash tracking this
  // project doesn't implement, and remain genuinely unsupported.
  static rmw_event_type_t _support_event[] = {
#ifdef RMW_ZENOH_PICO_GRAPH_CACHE
    RMW_EVENT_REQUESTED_QOS_INCOMPATIBLE,
    RMW_EVENT_OFFERED_QOS_INCOMPATIBLE,
    // RMW_EVENT_MESSAGE_LOST,
    RMW_EVENT_SUBSCRIPTION_MATCHED,
    RMW_EVENT_PUBLICATION_MATCHED,
#endif
    // RMW_EVENT_SUBSCRIPTION_INCOMPATIBLE_TYPE,
    // RMW_EVENT_PUBLISHER_INCOMPATIBLE_TYPE,
  };

  #define EVENT_TABLE_SIZE (sizeof(_support_event)/sizeof(rmw_event_type_t))

  typedef struct _EventStatus {
    size_t total_count;
    size_t total_count_change;
    size_t current_count;
    size_t current_count_change;
    bool changed;
    // Only meaningful for RMW_EVENT_REQUESTED_QOS_INCOMPATIBLE /
    // RMW_EVENT_OFFERED_QOS_INCOMPATIBLE -- which policy caused the most
    // recent incompatibility (rmw_*_qos_incompatible_event_status_t's own
    // documented field). rclpy's own default incompatible-QoS callback
    // reads this unconditionally once such an event is taken, so it has
    // to be a real rmw_qos_policy_kind_t value, never left at its
    // zero-initialized default (0 is not a valid rmw_qos_policy_kind_t --
    // see qos_policy_kind.h, every value there is a nonzero bit flag).
    rmw_qos_policy_kind_t last_policy_kind;
  } EventStatus;

  typedef struct _DataEventManager {
    z_owned_mutex_t mutex;

    // User callback that can be set via set_callback().
    rmw_event_callback_t callback;

    // User data that should be passed to the user callback.
    const void * user_data;

    // number of trigger requests made before the callback was set.
    size_t unread_count;

    // event status
    EventStatus event_status[EVENT_TABLE_SIZE];

    // rmw_wait condition
    z_owned_mutex_t condition_mutex;
    ZenohPicoWaitSetData * wait_set_data;

  } DataEventManager;

  extern void add_rmw_zenoh_pico_event_total(DataEventManager *event_mgr, rmw_event_type_t type, bool change);
  extern void add_rmw_zenoh_pico_event_current(DataEventManager *event_mgr, rmw_event_type_t type, bool change);
  extern void sub_rmw_zenoh_pico_event_current(DataEventManager *event_mgr, rmw_event_type_t type, bool change);
  extern void set_rmw_zenoh_pico_event_last_policy_kind(DataEventManager *event_mgr, rmw_event_type_t type, rmw_qos_policy_kind_t policy_kind);
  extern size_t get_rmw_zenoh_pico_event_current_count(DataEventManager *event_mgr, rmw_event_type_t type);
  extern bool is_rmw_zenoh_pico_event_changed(DataEventManager *event_mgr, rmw_event_type_t type);

  extern bool event_condition_check_and_attach(DataEventManager *event_data,
					ZenohPicoWaitSetData *wait_set_data);
  extern bool event_condition_detach_and_queue_is_empty(DataEventManager *event_data);

  extern void data_callback_init(DataEventManager *data_callback);
  extern void data_callback_set(DataEventManager *data_callback,
				const void * user_data,
				rmw_event_callback_t callback);

  extern void data_callback_trigger(DataEventManager *data_callback);

#if defined(__cplusplus)
}
#endif  // if defined(__cplusplus)

#endif
