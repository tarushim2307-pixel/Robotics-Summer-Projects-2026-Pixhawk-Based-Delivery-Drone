cd ~/PX4-Autopilot/Tools/simulation/gz/worlds
cp default.sdf default.sdf.bak

python3 -c '
with open("default.sdf", "r") as f:
    text = f.read()
parcel = """    <model name="parcel">
      <pose>2.0 0.0 0.05 0 0 0</pose>
      <link name="parcel_link">
        <inertial>
          <mass>0.15</mass>
          <inertia>
            <ixx>0.00025</ixx> <ixy>0</ixy> <ixz>0</ixz>
            <iyy>0.00025</iyy> <iyz>0</iyz> <izz>0.00025</izz>
          </inertia>
        </inertial>
        <collision name="parcel_collision">
          <geometry><box><size>0.12 0.12 0.10</size></box></geometry>
          <surface>
            <contact>
              <collide_bitmask>0x02</collide_bitmask>
            </contact>
          </surface>
        </collision>
        <visual name="parcel_visual">
          <geometry><box><size>0.12 0.12 0.10</size></box></geometry>
          <material>
            <ambient>0.9 0.4 0.1 1</ambient>
            <diffuse>0.9 0.4 0.1 1</diffuse>
          </material>
        </visual>
      </link>
    </model>
  </world>"""
if "model name=\"parcel\"" not in text:
    text = text.replace("</world>", parcel)
    with open("default.sdf", "w") as f:
        f.write(text)
    print("SUCCESS: Parcel added to default.sdf!")
else:
    print("Already added!")
'
