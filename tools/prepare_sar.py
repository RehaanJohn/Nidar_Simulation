"""Create a private, GNSS-free system startup tree without touching PX4 defaults."""
from pathlib import Path
import shutil
import os
import xml.etree.ElementTree as ET

def sensor_world(source, dest):
    """Fortress GPU lidar sees visuals, while actor collision cylinders are invisible."""
    import copy
    world = ET.parse(source)
    for link in world.findall(".//link[@name='body']"):
        body = link.find("collision[@name='body']")
        if body is None or body.find("geometry/cylinder") is None:
            continue
        visual = ET.SubElement(link, 'visual', name='range_surface')
        visual.append(copy.deepcopy(body.find('pose')))
        visual.append(copy.deepcopy(body.find('geometry')))
        ET.SubElement(visual, 'visibility_flags').text = '2'
        ET.SubElement(visual, 'cast_shadows').text = 'false'
    world.write(dest)


def prepare(build, root, gcs):
    shutil.copytree(build/'etc', root/'etc')
    init = root/'etc/init.d-posix'
    rc = init/'rcS'
    text = rc.read_text()
    assert 'uxrce_dds_ns="-n px4_$px4_instance"' in text
    rc.write_text(text.replace('uxrce_dds_ns="-n px4_$px4_instance"', 'uxrce_dds_ns=""'))
    link = init/'px4-rc.mavlink'
    link.write_text(f'mavlink start -x -u $((18570+px4_instance)) -o {gcs} -r 4000000 -f\n')
    with (init/'px4-rc.params').open('a') as f:
        f.write("""
param set SENS_EN_GPSSIM 0
param set EKF2_GPS_CTRL 0
param set EKF2_HGT_REF 0
param set EKF2_EV_CTRL 1
param set MIS_TAKEOFF_ALT 1.5
param set SIM_BAT_DRAIN 1200
param set SIM_BAT_MIN_PCT 0
""")
    model = Path(os.environ['PX4_DIR'])/'Tools/simulation/gz/models/x500_lidar_2d'
    dst = root/'models'/model.name
    shutil.copytree(model, dst)
    sdf = ET.parse(dst/'model.sdf')
    assert sdf.find(".//sensor[@name='airmouse_rgb']") is not None
    # A dedicated vertical beam provides a floor reference independent of EKF altitude.
    sdf.find(".//link[@name='base_link']").append(ET.fromstring("""
      <sensor name="sar_height" type="gpu_lidar">
        <pose>0 0 -0.08 0 1.570796 0</pose>
        <topic>/sar/height</topic><always_on>true</always_on><update_rate>30</update_rate>
        <ray><scan><horizontal><samples>5</samples><resolution>1</resolution>
        <min_angle>-0.03</min_angle><max_angle>0.03</max_angle></horizontal></scan>
        <range><min>0.04</min><max>4.0</max><resolution>0.005</resolution></range></ray>
      </sensor>"""))
    camera = sdf.find(".//sensor[@name='airmouse_rgb']/camera")
    ET.SubElement(camera, 'visibility_mask').text = '1'
    sdf.write(dst/'model.sdf')
    sensor_world(Path(os.environ['PX4_GZ_WORLDS'])/'nidar_airmouse.sdf',root/'nidar_airmouse.sdf')

if __name__ == '__main__':
    prepare(Path(os.environ['SAR_BUILD']), Path(os.environ['SAR_RUN']), int(os.environ['SAR_GCS']))
