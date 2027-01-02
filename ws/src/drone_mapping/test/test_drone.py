"""Model Gazebo drone pemetaan."""
from pathlib import Path
import re

import yaml

from drone_mapping.drone import model_sdf

CAMERA = Path(__file__).parents[1] / 'config/camera.yaml'


def test_nothing_visible_is_attached_to_the_camera():
    """Benda di sekeliling lensa pernah membuat gambar kosong setiap kali drone menghadap diagonal."""
    link = re.search(r'<link name="camera_link">.*?</link>', model_sdf(yaml.safe_load(CAMERA.read_text())), re.S)[0]
    assert link.count('<sensor') == 3
    assert '<visual' not in link
