# Route Optimization Studio

A Streamlit application for solving distance-minimizing route planning problems:

- **TSP (Travelling Salesperson Problem):** one vehicle visits every customer and returns to the depot.
- **CVRP (Capacitated Vehicle Routing Problem):** multiple vehicles serve all customers subject to vehicle-capacity constraints.

The application uses Google OR-Tools for optimization, Haversine great-circle distance estimates from latitude/longitude, and Folium for interactive route maps.

## Features

- Upload a CSV file or start with the built-in Kolkata sample dataset.
- Edit location data directly in the Streamlit interface.
- Select the depot.
- Choose TSP or multi-vehicle CVRP.
- Configure vehicle count, shared or individual vehicle capacities, search time, and initial-solution strategy.
- View route maps, per-vehicle summaries, stop sequences, and a distance matrix.
- Download route sequences and vehicle summaries as CSV files.

## Project files

```text
route_optimization_streamlit/
├── app.py
├── requirements.txt
└── README.md
```

A separate `Route_Optimization_App_Guide.docx` explains the application in detail.

## Requirements

- Python 3.9 or later (Python 3.10+ recommended)
- pip
- Internet access is not required to solve routes after packages are installed. The map uses the standard Folium tile layer, which generally requires internet access to display map tiles.

## Installation

Create and activate a virtual environment.

### Windows

```bash
python -m venv .venv
.venv\\Scripts\\activate
```

### macOS / Linux

```bash
python3 -m venv .venv
source .venv/bin/activate
```

Install dependencies:

```bash
pip install -r requirements.txt
```

## Run the application

From the project directory:

```bash
streamlit run app.py
```

Streamlit prints a local URL (normally `http://localhost:8501`). Open it in a browser.

## Input CSV format

The CSV must contain these columns (column names are case-insensitive after trimming whitespace):

| Column | Meaning | Example |
|---|---|---|
| `name` | Unique or recognizable location name | Customer 1 |
| `latitude` | Latitude in decimal degrees, from -90 to 90 | 22.5850 |
| `longitude` | Longitude in decimal degrees, from -180 to 180 | 88.3760 |
| `demand` | Non-negative integer quantity required at the location | 2 |

Example:

```csv
name,latitude,longitude,demand
Central Depot,22.5726,88.3639,0
Customer 1,22.5850,88.3760,2
Customer 2,22.5590,88.3500,3
Customer 3,22.5960,88.3450,1
```

Select one of the rows as the depot in the app. The depot demand is set to zero by the solver. Every other row is treated as a customer.

## How to use

1. Start the app and use the sample dataset or upload a CSV.
2. Review and, if needed, edit the location table.
3. Choose TSP for one vehicle or CVRP for multiple vehicles.
4. Select the depot.
5. For CVRP, enter vehicle capacity (same for all vehicles or individually).
6. Set the search time limit and initial solution strategy.
7. Click **Optimize routes**.
8. Inspect the map, route summary, stop sequence, and distance matrix.
9. Download the stop sequence or vehicle summary CSV.

## Optimization model

Let `d(i,j)` denote the estimated distance between locations `i` and `j`. The solver minimizes total route distance:

`minimize sum of d(i,j) * x(i,j,k)`

where `x(i,j,k)` is 1 when vehicle `k` travels from location `i` to location `j`, and 0 otherwise.

In CVRP mode, the total demand assigned to each vehicle cannot exceed its capacity. OR-Tools also enforces route continuity and customer assignment constraints.

### Distance calculation

The app uses the Haversine formula to estimate great-circle distance between coordinates. Distances are converted to integer metres for OR-Tools. This is a useful geographic approximation, but it is **not** a road-network distance or travel-time estimate.

## Important assumptions and limitations

- The app optimizes distance, not travel time, fuel, tolls, emissions, or monetary cost.
- Straight-line distances can differ substantially from actual road distances.
- Map route lines are straight segments between stops; they are not turn-by-turn road directions.
- There are no time windows, pickup-and-delivery precedence constraints, driver shifts, service durations, or vehicle compatibility rules in this version.
- Demand and capacity are integer quantities.
- A feasible CVRP requires total customer demand not to exceed total fleet capacity. Individual capacity distribution can still make a particular instance infeasible.
- OR-Tools uses heuristic search. A result is the best solution found within the configured search limit; it is not guaranteed to be a mathematical proof of global optimality.
- For large instances, increase the time limit and consider stronger input data and more specialized modeling.

## Troubleshooting

**`ModuleNotFoundError`**: Activate the correct virtual environment and run `pip install -r requirements.txt`.

**No feasible solution**: Check that demands are non-negative integers, total demand fits within total capacity, and each vehicle capacity is adequate for the customer allocation.

**CSV validation error**: Check the required column names and ensure coordinates and demands are numeric and within valid ranges.

**Map tiles do not appear**: Check internet access or tile-provider availability. Optimization itself does not depend on map tiles.

**Port already in use**: Run `streamlit run app.py --server.port 8502`.

## Technology stack

- [Streamlit](https://streamlit.io/) — user interface
- [Google OR-Tools](https://developers.google.com/optimization) — routing solver
- [Folium](https://python-visualization.github.io/folium/) and [streamlit-folium](https://github.com/randyzwitch/streamlit-folium) — map visualization
- NumPy and pandas — distance matrix and tabular data handling

## License

Use and adapt this project according to your organization's requirements. Review the licenses of third-party dependencies before redistribution.
