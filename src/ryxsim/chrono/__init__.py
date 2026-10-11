"""Project Chrono export: Wavefront OBJ meshes + lane paths in the .xodr inertial frame (z-up).

Chrono has no OpenDRIVE reader, so a scene is baked into one OBJ per material (terrain cover, road surface,
markings, furniture) plus a right-lane centreline path per road for ChPathFollowerDriver; scene.json lists
the files with colours.

    mesh.py      materials, MeshBuilder, OBJ writer and the scene.json of a folder
    terrain.py   the terrain grid mesh; write_terrain() for a bare terrain (`ryxsim terraform`)
    roads.py     road surfaces, markings, furniture and paths; write_chrono() for a scene (`ryxsim generate`)

The package itself imports nothing, so the terrain export does not load the road modules.
"""
