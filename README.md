# Dry-Run · Alangilan

A community flood-routing prototype for **Barangay Alangilan, Batangas City**. Open `index.html` in a browser. It needs no server and no internet connection, apart from the web font.

## What it does
- Shows the real street map of Alangilan: 1,357 road segments from OpenStreetMap, plus the Balagtas River, the creeks and the barangay boundary.
- Finds the fastest route for walking, motorcycle, tricycle, car or jeep/truck using Dijkstra's algorithm. One-way streets, footpaths (walking only) and dirt tracks (no cars or trucks) are respected.
- Lets residents and barangay officials tap a road and report how deep the flood is. Officials count right away. Resident reports need 2 confirmations.
- Lets you set a **rain level** (heavy rain or typhoon). Roads on low ground near the river and creeks are then treated as *possibly flooded* until someone reports the real depth.
- **Nearest safe place** routes you to the closest possible safe place that you can reach: the barangay hall, the schools or the BatStateU gym.
- Keeps the messages, CDRRMO report and hotline features of the original version.

## Data sources
- Roads, places, waterways and boundary: © OpenStreetMap contributors (ODbL), extracted December 2026.
- Ground elevation: Copernicus DEM (90 m), via the Open-Meteo elevation API.
- Batangas City lists Alangilan as one of its flood-prone barangays (GMA Regional TV, June 2024).

The flood-prone shading is a **terrain estimate** based on how low the ground is, whether it sits in a dip, and how close it is to the river or a creek. It is *not* an official MGB or Project NOAH hazard map. The "possible safe places" are not confirmed evacuation centers.

## Files
- `index.html`: page layout and styles. `main.css` holds a copy of the same styles.
- `java.js`: map drawing, pan and zoom, routing, reports and messages.
- `data.js`: the generated road graph. Don't edit it by hand.
- `tools/build.py` and `tools/data/`: the raw extract, and the script that turns it into `data.js`. Run it with `python3 tools/build.py`.
