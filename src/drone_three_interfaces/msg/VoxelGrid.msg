# Dense snapshot of the bounded 3D voxel map for planners (map frame). data index = (ix * ny + iy) * nz + iz (C order, x slowest).
# Cell (ix,iy,iz) covers [origin + (ix,iy,iz)*resolution, + resolution). Values: 0 UNKNOWN, 1 FREE, 2 OCCUPIED (includes the glass PROHIBITED layer).
# Unknown space and everything outside the window is NOT free.
std_msgs/Header header
float32 resolution
float32[3] origin_m                 # map-frame minimum corner of cell (0,0,0)
uint32 nx
uint32 ny
uint32 nz
uint8[] data
