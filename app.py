"""
Route Optimization Studio
Streamlit application for TSP and capacitated Vehicle Routing Problem (CVRP).
Run: streamlit run app.py
"""
from __future__ import annotations

import io
import math
from typing import Dict, List, Tuple

import folium
import numpy as np
import pandas as pd
import streamlit as st
from folium.plugins import Fullscreen
from ortools.constraint_solver import pywrapcp, routing_enums_pb2
from streamlit_folium import st_folium

st.set_page_config(
    page_title="Route Optimization Studio",
    page_icon="🗺️",
    layout="wide",
    initial_sidebar_state="expanded",
)

REQUIRED_COLUMNS = ["name", "latitude", "longitude", "demand"]

SAMPLE_DATA = pd.DataFrame(
    [
        {"name": "Central Depot", "latitude": 22.5726, "longitude": 88.3639, "demand": 0},
        {"name": "Customer 1", "latitude": 22.5850, "longitude": 88.3760, "demand": 2},
        {"name": "Customer 2", "latitude": 22.5590, "longitude": 88.3500, "demand": 3},
        {"name": "Customer 3", "latitude": 22.5960, "longitude": 88.3450, "demand": 1},
        {"name": "Customer 4", "latitude": 22.5480, "longitude": 88.3820, "demand": 2},
        {"name": "Customer 5", "latitude": 22.5780, "longitude": 88.4050, "demand": 2},
        {"name": "Customer 6", "latitude": 22.6100, "longitude": 88.3700, "demand": 1},
        {"name": "Customer 7", "latitude": 22.5350, "longitude": 88.3600, "demand": 2},
    ]
)


def haversine_km(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Great-circle distance between two latitude/longitude points."""
    radius_km = 6371.0088
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dlat = math.radians(lat2 - lat1)
    dlon = math.radians(lon2 - lon1)
    a = math.sin(dlat / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dlon / 2) ** 2
    return 2 * radius_km * math.asin(math.sqrt(a))


def build_distance_matrix(data: pd.DataFrame) -> np.ndarray:
    coords = data[["latitude", "longitude"]].to_numpy(dtype=float)
    n = len(coords)
    matrix = np.zeros((n, n), dtype=np.int64)
    for i in range(n):
        for j in range(n):
            # Integer metres are used by OR-Tools.
            matrix[i, j] = int(round(
                haversine_km(coords[i, 0], coords[i, 1], coords[j, 0], coords[j, 1]) * 1000
            ))
    return matrix


def validate_data(data: pd.DataFrame) -> Tuple[bool, str]:
    missing = [c for c in REQUIRED_COLUMNS if c not in data.columns]
    if missing:
        return False, f"Missing required columns: {', '.join(missing)}"
    if len(data) < 2:
        return False, "Provide a depot and at least one customer."
    if data["name"].isna().any() or (data["name"].astype(str).str.strip() == "").any():
        return False, "Every location must have a non-empty name."
    for col in ["latitude", "longitude", "demand"]:
        data[col] = pd.to_numeric(data[col], errors="coerce")
        if data[col].isna().any():
            return False, f"Column '{col}' must contain numeric values."
    if not data["latitude"].between(-90, 90).all():
        return False, "Latitude values must be between -90 and 90."
    if not data["longitude"].between(-180, 180).all():
        return False, "Longitude values must be between -180 and 180."
    if (data["demand"] < 0).any():
        return False, "Demand values cannot be negative."
    return True, ""


def optimize_routes(
    data: pd.DataFrame,
    depot_index: int,
    vehicle_count: int,
    capacities: List[int],
    time_limit_seconds: int,
    first_solution_name: str,
) -> Tuple[List[List[int]], int, str]:
    """Solve a distance-minimizing TSP/CVRP using OR-Tools."""
    matrix = build_distance_matrix(data)
    demands = data["demand"].round().astype(int).tolist()
    demands[depot_index] = 0

    manager = pywrapcp.RoutingIndexManager(len(matrix), vehicle_count, depot_index)
    routing = pywrapcp.RoutingModel(manager)

    def distance_callback(from_index: int, to_index: int) -> int:
        a = manager.IndexToNode(from_index)
        b = manager.IndexToNode(to_index)
        return int(matrix[a, b])

    transit_index = routing.RegisterTransitCallback(distance_callback)
    routing.SetArcCostEvaluatorOfAllVehicles(transit_index)

    if vehicle_count > 1:
        def demand_callback(from_index: int) -> int:
            node = manager.IndexToNode(from_index)
            return int(demands[node])

        demand_index = routing.RegisterUnaryTransitCallback(demand_callback)
        routing.AddDimensionWithVehicleCapacity(
            demand_index,
            0,
            capacities,
            True,
            "Capacity",
        )

    search = pywrapcp.DefaultRoutingSearchParameters()
    strategies = {
        "Path Cheapest Arc": routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC,
        "Parallel Cheapest Insertion": routing_enums_pb2.FirstSolutionStrategy.PARALLEL_CHEAPEST_INSERTION,
        "Savings": routing_enums_pb2.FirstSolutionStrategy.SAVINGS,
    }
    search.first_solution_strategy = strategies[first_solution_name]
    search.local_search_metaheuristic = routing_enums_pb2.LocalSearchMetaheuristic.GUIDED_LOCAL_SEARCH
    search.time_limit.FromSeconds(int(time_limit_seconds))

    solution = routing.SolveWithParameters(search)
    if solution is None:
        return [], 0, "No feasible solution found. Check vehicle capacity and demand totals."

    routes: List[List[int]] = []
    total_distance_m = 0
    for vehicle_id in range(vehicle_count):
        index = routing.Start(vehicle_id)
        route: List[int] = []
        route_distance = 0
        while not routing.IsEnd(index):
            node = manager.IndexToNode(index)
            route.append(node)
            previous_index = index
            index = solution.Value(routing.NextVar(index))
            route_distance += routing.GetArcCostForVehicle(previous_index, index, vehicle_id)
        route.append(manager.IndexToNode(index))
        if len(route) > 2:
            routes.append(route)
            total_distance_m += route_distance

    return routes, total_distance_m, "Optimal search completed (best solution found within the configured time limit)."


def route_details(data: pd.DataFrame, routes: List[List[int]], matrix: np.ndarray) -> Tuple[pd.DataFrame, pd.DataFrame]:
    summary_rows, stop_rows = [], []
    for vehicle_no, route in enumerate(routes, start=1):
        distance_m = sum(matrix[route[i], route[i + 1]] for i in range(len(route) - 1))
        load = sum(int(round(data.iloc[node]["demand"])) for node in route[1:-1])
        names = [str(data.iloc[node]["name"]) for node in route]
        summary_rows.append({
            "Vehicle": f"Vehicle {vehicle_no}",
            "Stops served": max(0, len(route) - 2),
            "Load": load,
            "Distance (km)": round(distance_m / 1000, 2),
            "Sequence": " → ".join(names),
        })
        for sequence, node in enumerate(route):
            stop_rows.append({
                "Vehicle": f"Vehicle {vehicle_no}",
                "Sequence": sequence,
                "Location": str(data.iloc[node]["name"]),
                "Latitude": float(data.iloc[node]["latitude"]),
                "Longitude": float(data.iloc[node]["longitude"]),
                "Demand": int(round(data.iloc[node]["demand"])),
            })
    return pd.DataFrame(summary_rows), pd.DataFrame(stop_rows)


def make_map(data: pd.DataFrame, routes: List[List[int]], depot_index: int) -> folium.Map:
    center = [float(data["latitude"].mean()), float(data["longitude"].mean())]
    fmap = folium.Map(location=center, zoom_start=12, control_scale=True)
    Fullscreen(position="topright").add_to(fmap)
    palette = ["#1f77b4", "#d62728", "#2ca02c", "#9467bd", "#ff7f0e",
               "#17becf", "#e377c2", "#8c564b", "#7f7f7f", "#bcbd22"]

    for idx, row in data.iterrows():
        is_depot = idx == depot_index
        folium.Marker(
            [row["latitude"], row["longitude"]],
            tooltip=str(row["name"]),
            popup=folium.Popup(
                f"<b>{row['name']}</b><br>Demand: {row['demand']}",
                max_width=250,
            ),
            icon=folium.Icon(color="green" if is_depot else "blue",
                             icon="home" if is_depot else "user",
                             prefix="fa"),
        ).add_to(fmap)

    for i, route in enumerate(routes):
        color = palette[i % len(palette)]
        points = [[float(data.iloc[n]["latitude"]), float(data.iloc[n]["longitude"])] for n in route]
        folium.PolyLine(points, color=color, weight=5, opacity=0.8,
                        tooltip=f"Vehicle {i + 1}").add_to(fmap)
    if len(data) > 1:
        bounds = [[float(r["latitude"]), float(r["longitude"])] for _, r in data.iterrows()]
        fmap.fit_bounds(bounds, padding=(25, 25))
    return fmap


st.title("🗺️ Route Optimization Studio")
st.caption("Plan distance-efficient delivery routes with TSP and capacity-constrained vehicle routing.")

with st.sidebar:
    st.header("Optimization settings")
    problem_type = st.radio("Problem type", ["TSP — one vehicle", "CVRP — multiple vehicles"])
    vehicle_count = 1 if problem_type.startswith("TSP") else st.number_input(
        "Number of vehicles", min_value=2, max_value=30, value=3, step=1
    )
    time_limit = st.slider("Search time limit (seconds)", 1, 60, 10)
    first_solution = st.selectbox(
        "Initial solution strategy",
        ["Path Cheapest Arc", "Parallel Cheapest Insertion", "Savings"],
        help="This controls how OR-Tools constructs its initial route solution.",
    )
    st.info("Distances are great-circle (Haversine) estimates, not live road-network distances.")

st.subheader("1. Location data")
uploaded = st.file_uploader("Upload a CSV file", type=["csv"], help="Required columns: name, latitude, longitude, demand")
if uploaded is not None:
    try:
        locations = pd.read_csv(uploaded)
        source_label = uploaded.name
    except Exception as exc:
        st.error(f"Could not read the CSV: {exc}")
        st.stop()
else:
    locations = SAMPLE_DATA.copy()
    source_label = "Built-in Kolkata sample data"

locations.columns = [str(c).strip().lower() for c in locations.columns]
if "demand" not in locations.columns:
    locations["demand"] = 0
valid, error = validate_data(locations)
if not valid:
    st.error(error)
    st.markdown("Expected CSV columns: `name`, `latitude`, `longitude`, `demand`.")
    st.stop()

locations["name"] = locations["name"].astype(str)
locations["demand"] = locations["demand"].round().astype(int)
st.caption(f"Data source: {source_label} · {len(locations)} locations")
edited = st.data_editor(
    locations,
    use_container_width=True,
    num_rows="dynamic",
    column_config={
        "latitude": st.column_config.NumberColumn("Latitude", format="%.6f"),
        "longitude": st.column_config.NumberColumn("Longitude", format="%.6f"),
        "demand": st.column_config.NumberColumn("Demand", min_value=0, step=1),
    },
)
edited.columns = [str(c).strip().lower() for c in edited.columns]
valid, error = validate_data(edited)
if not valid:
    st.error(error)
    st.stop()
edited["demand"] = edited["demand"].round().astype(int)

depot_name = st.selectbox("Depot / starting and ending location", edited["name"].tolist())
depot_index = int(edited.index[edited["name"] == depot_name][0])

if int(vehicle_count) > 1:
    total_demand = int(edited.loc[edited.index != depot_index, "demand"].sum())
    default_capacity = max(1, math.ceil(total_demand / int(vehicle_count)))
    capacity_mode = st.radio("Vehicle capacity", ["Same capacity for every vehicle", "Set capacity per vehicle"], horizontal=True)
    if capacity_mode == "Same capacity for every vehicle":
        common_capacity = st.number_input("Capacity per vehicle", min_value=1, value=default_capacity, step=1)
        capacities = [int(common_capacity)] * int(vehicle_count)
    else:
        capacity_cols = st.columns(min(int(vehicle_count), 4))
        capacities = []
        for i in range(int(vehicle_count)):
            with capacity_cols[i % len(capacity_cols)]:
                capacities.append(int(st.number_input(f"Vehicle {i+1} capacity", min_value=1, value=default_capacity, key=f"cap_{i}")))
    if total_demand > sum(capacities):
        st.warning(f"Total demand ({total_demand}) exceeds combined fleet capacity ({sum(capacities)}). A feasible solution is impossible.")
else:
    capacities = [0]

st.subheader("2. Run optimization")
left, right = st.columns([1, 3])
with left:
    run = st.button("🚀 Optimize routes", type="primary", use_container_width=True)
with right:
    st.write("The solver minimizes total estimated distance while assigning each customer to exactly one vehicle.")

if run:
    if int(vehicle_count) > 1 and total_demand > sum(capacities):
        st.error("Increase vehicle capacity or add vehicles before optimizing.")
    else:
        with st.spinner("Solving the routing problem..."):
            routes, total_m, message = optimize_routes(
                edited.reset_index(drop=True), depot_index, int(vehicle_count),
                capacities, int(time_limit), first_solution
            )
        if not routes:
            st.error(message)
        else:
            st.session_state["route_result"] = {
                "data": edited.reset_index(drop=True),
                "routes": routes,
                "total_m": total_m,
                "depot_index": depot_index,
                "vehicle_count": int(vehicle_count),
                "message": message,
            }

result = st.session_state.get("route_result")
if result is not None:
    data = result["data"]
    routes = result["routes"]
    # Avoid showing stale results against a newly changed location table.
    current_signature = tuple(map(tuple, edited.reset_index(drop=True)[REQUIRED_COLUMNS].astype(str).to_numpy()))
    result_signature = tuple(map(tuple, data[REQUIRED_COLUMNS].astype(str).to_numpy()))
    if current_signature != result_signature or result["depot_index"] != depot_index or result["vehicle_count"] != int(vehicle_count):
        st.info("Location data or settings have changed. Run optimization again to refresh the displayed solution.")
    else:
        matrix = build_distance_matrix(data)
        summary, stops = route_details(data, routes, matrix)
        st.divider()
        st.subheader("3. Optimization results")
        c1, c2, c3 = st.columns(3)
        c1.metric("Total estimated distance", f"{result['total_m']/1000:.2f} km")
        c2.metric("Vehicles used", len(routes))
        c3.metric("Customers served", len(data) - 1)
        st.caption(result["message"])

        tab_map, tab_routes, tab_stops, tab_matrix = st.tabs(["🗺️ Route map", "🚚 Route summary", "📍 Stop sequence", "📏 Distance matrix"])
        with tab_map:
            st_folium(make_map(data, routes, depot_index), use_container_width=True, height=560, returned_objects=[])
            st.caption("Route lines connect stops in the computed visit order. Lines are straight geographic segments.")
        with tab_routes:
            st.dataframe(summary, use_container_width=True, hide_index=True)
        with tab_stops:
            st.dataframe(stops, use_container_width=True, hide_index=True)
        with tab_matrix:
            km_matrix = matrix.astype(float) / 1000
            matrix_df = pd.DataFrame(km_matrix, index=data["name"], columns=data["name"]).round(2)
            st.dataframe(matrix_df, use_container_width=True)

        csv_buffer = io.StringIO()
        stops.to_csv(csv_buffer, index=False)
        st.download_button(
            "⬇️ Download optimized stop sequence (CSV)",
            data=csv_buffer.getvalue(),
            file_name="optimized_routes.csv",
            mime="text/csv",
        )
        summary_buffer = io.StringIO()
        summary.to_csv(summary_buffer, index=False)
        st.download_button(
            "⬇️ Download vehicle summary (CSV)",
            data=summary_buffer.getvalue(),
            file_name="route_summary.csv",
            mime="text/csv",
        )

with st.expander("CSV format and modeling assumptions"):
    st.markdown(
        """
        **Required columns:** `name`, `latitude`, `longitude`, `demand`.

        - Each row represents one location. Choose one row as the depot.
        - `demand` is a non-negative integer quantity (for example, parcels or units).
        - The depot demand is treated as zero by the optimizer.
        - In TSP mode, one vehicle visits every customer and returns to the depot.
        - In CVRP mode, each customer is assigned to one vehicle, and each vehicle's total assigned demand must not exceed its capacity.
        - All vehicles start and finish at the selected depot.
        - The objective is to minimize the sum of route distances.
        """
    )

st.markdown("---")
st.caption("Route Optimization Studio · Built with Streamlit, Google OR-Tools, Folium and Haversine distance calculations.")
