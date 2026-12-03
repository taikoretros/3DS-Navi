#ifndef MAP_VIEW_H
#define MAP_VIEW_H

/*
 * map_view.h  --  Which tiles cover the screen, and where to draw them.
 *
 * All positions are world pixels at the current zoom. The map's centre point
 * always lands on the centre of the screen, which is what the crosshair, route
 * overlay and GPS marker all assume.
 */

#define MAP_TILE_SIZE 256

typedef struct {
    int first_tile_x;   /* tile drawn in the left column                */
    int first_tile_y;   /* tile drawn in the top row                    */
    int columns;
    int rows;
    int origin_x;       /* screen x of the left column, zero or negative */
    int origin_y;       /* screen y of the top row, zero or negative     */
} MapViewGrid;

static inline int map_view_floor_div(int value, int divisor) {
    int q = value / divisor;
    return (value % divisor != 0 && value < 0) ? q - 1 : q;
}

static inline void map_view_grid(int center_px, int center_py,
                                 int screen_width, int screen_height,
                                 MapViewGrid *grid) {
    int left = center_px - screen_width / 2;
    int top = center_py - screen_height / 2;

    grid->first_tile_x = map_view_floor_div(left, MAP_TILE_SIZE);
    grid->first_tile_y = map_view_floor_div(top, MAP_TILE_SIZE);
    grid->columns = map_view_floor_div(left + screen_width - 1, MAP_TILE_SIZE) - grid->first_tile_x + 1;
    grid->rows = map_view_floor_div(top + screen_height - 1, MAP_TILE_SIZE) - grid->first_tile_y + 1;
    grid->origin_x = grid->first_tile_x * MAP_TILE_SIZE - left;
    grid->origin_y = grid->first_tile_y * MAP_TILE_SIZE - top;
}

#endif /* MAP_VIEW_H */
