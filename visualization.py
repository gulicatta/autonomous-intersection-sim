import matplotlib.pyplot as plt
import config as cfg


def draw_intersection(ax):
    # background
    ax.set_facecolor('#2e8b57')
    # without this the scene is stretched as soon as the window is resized, and
    # the vehicle rectangles no longer match their real footprint
    ax.set_aspect('equal', adjustable='box')
    road_width = cfg.VIS_ROAD_WIDTH
    hw = road_width / 2

    # horizontal and vertical roads
    ax.add_patch(plt.Rectangle((-cfg.VIS_EXT, -hw), cfg.VIS_TOT_LEN,
                 # starting point, width, height, color, zorder for layering
                               road_width, color='#333333', zorder=1))
    ax.add_patch(plt.Rectangle((-hw, -cfg.VIS_EXT), road_width,
                 cfg.VIS_TOT_LEN, color='#333333', zorder=1))

    # lane lines
    ax.plot([-cfg.VIS_EXT, -hw], [0, 0], color='white',
            linewidth=2, linestyle='--', zorder=2)  # x coordinates, y coordinates
    ax.plot([hw, cfg.VIS_EXT], [0, 0], color='white',
            linewidth=2, linestyle='--', zorder=2)
    ax.plot([0, 0], [-cfg.VIS_EXT, -hw], color='white',
            linewidth=2, linestyle='--', zorder=2)
    ax.plot([0, 0], [hw, cfg.VIS_EXT], color='white',
            linewidth=2, linestyle='--', zorder=2)

    # boundary lines
    for pos in [hw, -hw]:
        ax.plot([-cfg.VIS_EXT, -hw], [pos, pos],
                color='white', linewidth=2, zorder=2)
        ax.plot([hw, cfg.VIS_EXT], [pos, pos],
                color='white', linewidth=2, zorder=2)
        ax.plot([pos, pos], [-cfg.VIS_EXT, -hw],
                color='white', linewidth=2, zorder=2)
        ax.plot([pos, pos], [hw, cfg.VIS_EXT],
                color='white', linewidth=2, zorder=2)

    # stop lines
    ax.plot([-hw, -hw], [-hw, 0], color='white', linewidth=4, zorder=2)
    ax.plot([hw, hw], [0, hw], color='white', linewidth=4, zorder=2)
    ax.plot([0, hw], [-hw, -hw], color='white', linewidth=4, zorder=2)
    ax.plot([-hw, 0], [hw, hw], color='white', linewidth=4, zorder=2)
