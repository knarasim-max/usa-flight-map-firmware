#pragma once
// Replaces the NYC station_data.h.
//
// The USA board is a plain 32 x 32 grid laid over the map, so an aircraft's
// LED is worked out directly from its latitude/longitude.
//
// The projections below MUST match the silkscreen (make_usa_map_insets.py)
// and the note on the LED_Matrix schematic sheet.
//
// Main map: plate carree (longitude and latitude both linear), true shape at
// about 38N. Each LED covers 1.85 deg of longitude by 1.5 deg of latitude
// (about 160 x 165 km):
//   LED centre (row r, column c, both 1-based):
//     lat = 60 - 1.5 x (r - 0.5)        lon = -125.5 + 1.85 x (c - 0.5)
// The lower 48 states fill about rows 8-24; the rest of the grid shows
// southern Canada, Mexico and the Caribbean.
//
// Two insets sit in the empty Pacific corner (bottom left). Their LEDs belong
// to the inset only - aircraft over the Pacific/Mexico area underneath them
// are not shown:
//   Alaska: columns 1-7, rows 25-30 (42 LEDs), ~7.6 x 3.8 deg per LED
//   Hawaii: columns 8-13, rows 30-32 (18 LEDs), ~1.4 x 1.4 deg per LED
#include <Arduino.h>

// Main map rectangle (outer edges of the 32 x 32 grid)
static constexpr float MAP_LON_MIN = -125.5f;
static constexpr float MAP_LON_MAX = -66.3f;   // -125.5 + 32 x 1.85
static constexpr float MAP_LAT_MIN = 12.0f;    // 60 - 32 x 1.5
static constexpr float MAP_LAT_MAX = 60.0f;

#define GRID_COLS 32
#define GRID_ROWS 32
#define GRID_PIXELS (GRID_COLS * GRID_ROWS)

static_assert(LED_NORTH_ROWS + LED_CENTRAL_ROWS + LED_SOUTH_ROWS == GRID_ROWS,
              "LED_NORTH_ROWS + LED_CENTRAL_ROWS + LED_SOUTH_ROWS must add up to 32 - "
              "check platformio.ini against the schematic.");

static constexpr int LED_NORTH_PIXELS   = LED_NORTH_ROWS * GRID_COLS;
static constexpr int LED_CENTRAL_PIXELS = LED_CENTRAL_ROWS * GRID_COLS;
static constexpr int LED_SOUTH_PIXELS   = LED_SOUTH_ROWS * GRID_COLS;

// An inset: a block of whole LEDs with its own linear lat/lon mapping.
// (col0, row0 are 0-based; lonW/latN are the outer west/north edges of the block.)
struct InsetMap
{
    const char *name;
    int8_t col0, row0, cols, rows;
    float lonW, latN, dLon, dLat;
};
static const InsetMap INSETS[] = {
    {"Alaska", 0, 24, 7, 6, -178.3724f, 74.4230f, 7.62216f, 3.82199f},
    {"Hawaii", 7, 29, 6, 3, -161.9119f, 22.6873f, 1.43730f, 1.39152f},
};
static const int NUM_INSETS = sizeof(INSETS) / sizeof(INSETS[0]);

// Which inset (if any) owns a grid cell (0-based). Returns -1 for the main map.
static inline int insetAtCell(int row, int col)
{
    for (int i = 0; i < NUM_INSETS; i++)
    {
        const InsetMap &m = INSETS[i];
        if (row >= m.row0 && row < m.row0 + m.rows && col >= m.col0 && col < m.col0 + m.cols)
            return i;
    }
    return -1;
}

// Lat/lon -> grid cell (0-based; row 0 = top/north, col 0 = left/west).
// Returns false if the point is not shown anywhere on the map.
static inline bool latLonToCell(float lat, float lon, int &row, int &col)
{
    if (lon >= 180.0f)
        lon -= 360.0f;
    else if (lon < -180.0f)
        lon += 360.0f;

    // Main map first. Its cells under the insets show nothing.
    if (lat >= MAP_LAT_MIN && lat < MAP_LAT_MAX && lon >= MAP_LON_MIN && lon < MAP_LON_MAX)
    {
        col = (int)((lon - MAP_LON_MIN) * GRID_COLS / (MAP_LON_MAX - MAP_LON_MIN));
        row = (int)((MAP_LAT_MAX - lat) * GRID_ROWS / (MAP_LAT_MAX - MAP_LAT_MIN));
        col = constrain(col, 0, GRID_COLS - 1);
        row = constrain(row, 0, GRID_ROWS - 1);
        return insetAtCell(row, col) < 0;
    }

    // Then Alaska and Hawaii.
    for (int i = 0; i < NUM_INSETS; i++)
    {
        const InsetMap &m = INSETS[i];
        float fc = (lon - m.lonW) / m.dLon, fr = (m.latN - lat) / m.dLat;
        if (fc < 0.0f || fr < 0.0f || fc >= m.cols || fr >= m.rows)
            continue;
        col = m.col0 + (int)fc;
        row = m.row0 + (int)fr;
        return true;
    }
    return false;
}

// Grid cell -> index into the single leds[] array.
//
// PCB wiring (see the KiCad layout): every row is wired west -> east
// (D<row>01 DOUT -> D<row>02 DIN ... -> D<row>32), and the last LED of a row
// feeds the FIRST LED of the next row through a return trace - i.e. the grid
// is progressive, NOT serpentine. The North chain starts at row 1, Central
// at row 13 and South at row 22, so the three chains laid end to end are
// exactly row-major order. That lets leds[] be one flat array that the three
// FastLED controllers each take a slice of.
static inline uint16_t cellToLed(int row, int col)
{
    return (uint16_t)(row * GRID_COLS + col);
}

// Areas queried on the flight API, as (lat, lon) centres of circles.
// Generated so that every part of the map (main map and both insets) that is
// within about 60 nm of land lies within 97% of the radius of at least one
// circle (greedy cover, north to south). Open ocean far from any coast is
// skipped, and circles that cover only Canada, Mexico or the Caribbean still
// light the LEDs over those areas.
//
// Over the busiest airspace (Chicago-Atlanta-Florida-Boston and the
// California coast) the circles are 150 nm instead of 250 nm. A 250 nm circle
// there can return a very long reply that times out or is cut off part way,
// leaving that region empty; a 150 nm circle holds about a third as many
// aircraft.
struct QueryArea
{
    float lat, lon;
    int16_t radiusNm;
};
static const QueryArea QUERY_AREAS[] = {
    {68.75f, -129.75f, 250}, {68.00f, -171.75f, 250}, {68.00f, -159.00f, 250},
    {67.25f, -146.25f, 250}, {65.00f, -163.50f, 250}, {65.00f, -132.75f, 250},
    {59.75f, -154.50f, 250}, {59.75f, -144.00f, 250}, {59.00f, -173.25f, 250},
    {58.25f, -129.75f, 250}, {56.75f, -111.00f, 250}, {56.75f, -102.00f, 250},
    {56.75f, -81.00f, 250}, {56.00f, -165.75f, 250}, {56.00f, -122.25f, 250},
    {56.00f, -117.75f, 250}, {56.00f, -102.75f, 250}, {56.00f, -95.25f, 250},
    {56.00f, -79.50f, 250}, {56.00f, -73.50f, 250}, {56.00f, -69.00f, 250}, {53.00f, -88.50f, 250},
    {52.25f, -158.25f, 250}, {51.50f, -128.25f, 250}, {50.75f, -122.25f, 250},
    {49.25f, -174.75f, 250}, {49.25f, -111.00f, 250}, {49.25f, -105.75f, 250},
    {48.50f, -99.00f, 250}, {48.50f, -77.25f, 250}, {48.50f, -69.75f, 250}, {47.75f, -95.25f, 250},
    {47.75f, -81.75f, 250}, {46.25f, -88.50f, 250}, {44.75f, -120.00f, 250},
    {44.75f, -109.50f, 250}, {44.00f, -119.25f, 250}, {44.00f, -98.25f, 250},
    {42.50f, -84.00f, 150}, {42.50f, -79.00f, 150}, {42.50f, -70.50f, 250}, {42.00f, -90.50f, 150},
    {42.00f, -87.50f, 150}, {42.00f, -76.50f, 150}, {42.00f, -74.00f, 150}, {42.00f, -71.00f, 150},
    {41.00f, -106.50f, 250}, {40.50f, -82.00f, 150}, {39.50f, -126.75f, 250},
    {39.00f, -88.50f, 150}, {38.75f, -117.00f, 250}, {38.50f, -76.50f, 150},
    {38.00f, -114.75f, 250}, {38.00f, -96.75f, 250}, {37.50f, -120.00f, 150},
    {37.50f, -83.00f, 150}, {37.50f, -73.50f, 150}, {36.00f, -120.00f, 150}, {36.00f, -88.50f, 150},
    {36.00f, -77.50f, 150}, {35.75f, -92.25f, 250}, {34.25f, -102.75f, 250}, {34.00f, -83.00f, 150},
    {33.50f, -109.50f, 250}, {33.00f, -83.00f, 150}, {33.00f, -75.50f, 150},
    {32.50f, -118.50f, 150}, {32.00f, -96.75f, 250}, {32.00f, -90.75f, 250}, {32.00f, -85.50f, 150},
    {32.00f, -80.50f, 150}, {31.50f, -91.00f, 150}, {31.50f, -88.50f, 150}, {29.75f, -114.75f, 250},
    {29.00f, -101.25f, 250}, {28.00f, -84.00f, 150}, {27.50f, -93.00f, 250},
    {26.75f, -106.50f, 250}, {26.00f, -108.75f, 250}, {26.00f, -83.25f, 250},
    {26.00f, -78.75f, 250}, {24.50f, -100.50f, 250}, {24.50f, -80.25f, 250},
    {20.75f, -114.75f, 250}, {20.75f, -108.75f, 250}, {20.75f, -101.25f, 250},
    {20.75f, -84.75f, 250}, {20.75f, -75.75f, 250}, {20.75f, -74.25f, 250}, {20.00f, -157.50f, 250},
    {19.25f, -70.50f, 250}, {17.75f, -96.75f, 250}, {17.75f, -90.75f, 250}, {17.75f, -90.00f, 250},
    {17.00f, -89.25f, 250}, {16.25f, -80.25f, 250}, {16.25f, -69.75f, 250}, {14.00f, -86.25f, 250},
    {13.25f, -103.50f, 250}, {11.75f, -71.25f, 250}, {10.25f, -93.00f, 250},
};
static const int NUM_QUERY_AREAS = sizeof(QUERY_AREAS) / sizeof(QUERY_AREAS[0]);
