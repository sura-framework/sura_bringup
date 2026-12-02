import pytest

from sura_bringup.profiles import DUAL_ALPHA_CONTROLLERS, normalize_description_arms


def test_legacy_alpha_layouts():
    assert normalize_description_arms("dual") == {
        "layout": "dual",
        "family": "alpha",
        "prefixes": ["alpha_left/", "alpha_right/"],
        "manager_namespace": "alpha/controller",
        "topic_prefix": "alpha",
        "controllers": DUAL_ALPHA_CONTROLLERS,
    }
    assert normalize_description_arms("single_alpha")["prefixes"] == ["alpha_left/"]


@pytest.mark.parametrize("layout,prefixes", [
    ("single", ["bravo/"]),
    ("dual", ["bravo_left/", "bravo_right/"]),
])
def test_girona_bravo_mapping(layout, prefixes):
    profile = {
        "layout": layout,
        "family": "bravo",
        "prefixes": prefixes,
        "manager_namespace": "bravo/controller",
        "topic_prefix": "bravo",
        "controllers": ["joint_state_broadcaster", "bravo_joint_trajectory_controller"],
    }
    assert normalize_description_arms(profile) == profile
    assert normalize_description_arms({"layout": layout, "family": "bravo"})["prefixes"] == prefixes
