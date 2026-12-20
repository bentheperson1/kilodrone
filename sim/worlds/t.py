import trimesh

mesh = trimesh.load("/home/ben/kilodrone/sim/worlds/Assem2_megadrone.STL")
bounds = mesh.bounds * 0.001  # mm to m, matches the <scale> in the world
center = (bounds[0] + bounds[1]) / 2
size = bounds[1] - bounds[0]

# the -1.5708 roll maps mesh coordinates (x, y, z) to link coordinates (x, z, -y)
print("frame size in link axes (x, y, z):", size[0], size[2], size[1])
print("visual pose x:", -center[0])
print("visual pose y:", -center[2])
print("visual pose z to center vertically:", center[1])