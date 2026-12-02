#pragma once
#include <cstddef>
#include <cstdint>
enum WorkCount { trace_rays, instance_nodes, instance_bounds, mesh_entries, mesh_nodes, planar_pretests, triangle_tests, triangle_hits, work_field_count };
extern "C" LV_API uint64_t* lv_bvh_lab_counters();
