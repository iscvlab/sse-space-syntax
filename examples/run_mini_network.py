"""
SSE Space Syntax Example: Synthetic Grid & Irregular Urban Network
Demonstrates end-to-end workflow:
1. Creating or importing network lines
2. Snapping endpoints and healing micro-gaps
3. Planarizing and noding segment intersections
4. Constructing the CSR Angular Dual Graph (Tulip-1024)
5. Solving Hillier Choice (NACH) and Integration (NAIN) across multiple radii (R400m, R800m, Rn)
6. Exporting to GeoJSON with standardized Space Syntax properties
"""

import os
import sys
import numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import connected_components
from shapely.geometry import LineString

# Ensure sse package is importable when executed directly
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from sse.core.snapping import snap_endpoints_rtree  # noqa: E402
from sse.core.topology import planarize_and_node, explode_to_2point_segments  # noqa: E402
from sse.core.graph import CSRDualGraph  # noqa: E402
from sse.core.solvers_segment import solve_angular_segment_analysis  # noqa: E402
from sse.io_handlers.geojson_io import write_geojson  # noqa: E402


def main():
    print("=== SSE — Space Syntax Engine Demo ===")

    # 1. Synthesize a sample urban street network (coordinates in meters)
    print("\n[Step 1] Synthesizing street centerline geometries...")
    streets = [
        # Main Arterials (East-West)
        LineString([(0, 0), (800, 0)]),
        LineString([(0, 400), (800, 400)]),
        LineString([(0, 800), (800, 800)]),

        # Main Arterials (North-South)
        LineString([(0, 0), (0, 800)]),
        LineString([(400, 0), (400, 800)]),
        LineString([(800, 0), (800, 800)]),

        # Diagonal Through-Corridor (High choice spine)
        LineString([(0, 0), (800, 800)]),

        # Secondary Local Streets
        LineString([(200, 0), (200, 400)]),
        LineString([(600, 400), (600, 800)]),
        LineString([(0, 200), (400, 200)]),
        LineString([(400, 600), (800, 600)]),

        # Cul-de-sac / Dead-end street (low integration & choice)
        LineString([(200, 200), (200, 320)]),
    ]
    print(f"  Synthesized {len(streets)} raw street centerlines.")

    # 2. Watertight Snapping
    print("\n[Step 2] Snapping endpoints (tolerance = 2.0m)...")
    healed_streets = snap_endpoints_rtree(streets, tolerance_m=2.0)
    print(f"  Snapped {len(healed_streets)} lines.")

    # 3. Planarize, node intersections, and explode to 2-point segments
    print("\n[Step 3] Planarizing and exploding intersections...")
    noded_segments = explode_to_2point_segments(planarize_and_node(healed_streets))
    print(f"  Generated {len(noded_segments)} 2-point road segments.")

    # 4. Construct CSR Angular Dual Graph (Tulip-1024)
    print("\n[Step 4] Constructing CSR Angular Dual Graph (Tulip-1024)...")
    graph, seg_records = CSRDualGraph.from_segments(noded_segments, tulip_bins=1024)
    num_edges = len(graph.target_nodes) // 2
    adj = csr_matrix(
        (np.ones(len(graph.target_nodes), dtype=np.int8), graph.target_nodes, graph.row_offsets),
        shape=(graph.num_nodes, graph.num_nodes),
    )
    n_components, labels = connected_components(adj, directed=False)
    main_comp_size = int(np.bincount(labels).max()) if graph.num_nodes > 0 else 0
    main_comp_pct = round(100.0 * main_comp_size / max(graph.num_nodes, 1), 1)
    print(f"  Nodes (Segments): {graph.num_nodes}")
    print(f"  Edges (Angular Transitions): {num_edges}")
    print(
        f"  Connected Component: {main_comp_pct}% ({main_comp_size} segments, {n_components} component(s))"
    )

    # 5. Solve Space Syntax Metrics (Exact Hillier Tulip-1024 ASA)
    radii = [400.0, 800.0, float("inf")]
    print(f"\n[Step 5] Solving Tulip-1024 ASA metrics (Radii = {radii})...")
    results = solve_angular_segment_analysis(
        graph, metric_radii=radii, include_normalized=True
    )

    print("\n  Summary of Solved Metrics:")
    for metric_name, vals in results.items():
        arr = np.asarray(vals, dtype=np.float64)
        finite = arr[np.isfinite(arr)]
        if finite.size == 0:
            continue
        min_v, max_v, avg_v = float(finite.min()), float(finite.max()), float(finite.mean())
        print(f"    - {metric_name:22s}: min={min_v:8.4f}, max={max_v:8.4f}, avg={avg_v:8.4f}")

    # 6. Export to GeoJSON
    out_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "output")
    os.makedirs(out_dir, exist_ok=True)
    out_file = os.path.join(out_dir, "sample_network_analyzed.geojson")

    features = []
    for i, rec in enumerate(seg_records):
        props = {
            "segment_id": i,
            "length_m": round(rec["length_m"], 2),
            "nach_r400": float(results["nach_r400"][i]),
            "nach_r800": float(results["nach_r800"][i]),
            "nach_rn": float(results["nach_rn"][i]),
            "nain_r400": float(results["nain_r400"][i]),
            "nain_r800": float(results["nain_r800"][i]),
            "nain_rn": float(results["nain_rn"][i]),
        }
        features.append({"geometry": rec["geom"], "properties": props})

    write_geojson(features, out_file)
    print(f"\n[SUCCESS] Sample analyzed network saved to: {out_file}")


if __name__ == "__main__":
    main()
