Photo fit behind blender/body.py (exterior v6 lines, v7 surfaces).

obs_main.py, obs_p4.py, obs_extra.py   corner positions and edge curves read from Tesla's six official photos (pixels)
mkprob.py                              builds the problem file:  python mkprob.py prob.json P1,P2,P3,P4,P5,P6 250
ba.py                                  solves cameras + corners:  python ba.py prob.json out.json
solved_cameras_and_corners.json        the result that body.py was built from (median error 1.3 px)
geom.py                                back-projection helpers (pixel ray -> point on a plane or surface)
check_model.py                         compares the current body.py with the photo read-outs (lines, outlines, rear landmarks):
                                       python check_model.py            (key=value overrides ROLL entries, e.g. drop=30 b=0.5)

Run with Blender's bundled Python (it has numpy; body.py itself is plain Python):
/Applications/Blender.app/Contents/Resources/5.3/python/bin/python3.13
