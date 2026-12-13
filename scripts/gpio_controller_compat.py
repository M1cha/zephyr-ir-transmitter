import pickle
import os
import sys

edt_path = sys.argv[1]
property_name = sys.argv[2]

sys.path.insert(
    0, os.path.join(os.environ["ZEPHYR_BASE"], "scripts/dts/python-devicetree/src")
)

with open(edt_path, "rb") as f:
    edt = pickle.load(f)

node = edt.get_node("/zephyr,user")
if node is None:
    raise Exception("No zephyr,user node found")
if not property_name in node.props:
    raise Exception(f"zephyr,user doesn't have a property named {property_name}")

gpios = node.props[property_name]
if len(gpios.val) != 1:
    raise Exception(f"{property_name} doesn't have exactly one gpio")

gpio = gpios.val[0]
print(gpio.controller.compats[0])
