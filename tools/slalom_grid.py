"""Local Dijkstra scores shared by offline labels and the physical slalom reference."""
import math


def target_values(hits, bearing, distance, vectors):
    """Dijkstra cost to the goal on a local lidar grid, one score per candidate segment."""
    import numpy as np
    from scipy.ndimage import distance_transform_edt
    from skimage.graph import MCP_Geometric
    center = 51
    grid = np.ones((103, 103), dtype=bool)
    for angle, proximity in hits:
        a = angle*math.pi/6-bearing
        r = 40*(1.-proximity)
        grid[center+round(r*math.cos(a)), center+round(r*math.sin(a))] = False
    clearance = distance_transform_edt(grid)*.10
    # A finite penalty still gives a direction out when the axle is inside the margin.
    cost = 1.+14.*np.clip((.70-clearance)/.30, 0., 1.)**2
    goal = (center + min(49, round(distance*10)), center)
    potential, _ = MCP_Geometric(cost).find_costs([goal])
    length = min(13, round(distance*10))
    # cos(+60°)*13 and cos(-60°)*13 must land on the same side of the 6.5 tie.
    samples = vectors[:, :, None]*np.arange(1, length+1)
    ix, iz = (center+np.rint(np.round(samples, 10)).astype(int)).transpose(1, 0, 2)
    progress = (potential[center, center]-potential[ix[:, -1], iz[:, -1]])/length
    # Penalize swept paths, including rays that would cut through a thin barrier.
    score = progress - (cost[ix, iz]-1.).mean(axis=1)
    return np.clip(score, -2., 1.25)
