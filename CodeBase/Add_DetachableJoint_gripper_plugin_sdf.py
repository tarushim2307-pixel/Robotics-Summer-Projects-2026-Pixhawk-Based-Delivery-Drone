cd ~/PX4-Autopilot/Tools/simulation/gz/models/x500
cp model.sdf model.sdf.bak

python3 -c '
with open("model.sdf", "r") as f:
    text = f.read()
plugin = """    <plugin filename="gz-sim-detachable-joint-system" name="gz::sim::systems::DetachableJoint">
      <parent_link>base_link</parent_link>
      <child_model>parcel</child_model>
      <child_link>parcel_link</child_link>
      <detach_topic>/parcel/detach</detach_topic>
      <attach_topic>/parcel/attach</attach_topic>
      <output_topic>/parcel/state</output_topic>
    </plugin>
  </model>"""
if "DetachableJoint" not in text:
    text = text.replace("</model>", plugin)
    with open("model.sdf", "w") as f:
        f.write(text)
    print("SUCCESS: DetachableJoint added to x500/model.sdf!")
else:
    print("Already added!")
'
