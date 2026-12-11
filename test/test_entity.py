from copy import deepcopy
import unittest

import PyKDL as kdl
import rospy

from ed_msgs.msg import EntityInfo
from geometry_msgs.msg import Pose, Quaternion

from ed.entity import Entity, from_entity_info
from ed.volume import BoxVolume


class TestShape(unittest.TestCase):
    def test_entity_equal(self):
        """
        Two empty entities should be equal
        """
        pose = kdl.Frame.Identity()
        e1 = Entity("dummy", None, "map", pose, None, {}, None, rospy.Time())
        e2 = deepcopy(e1)
        self.assertEqual(e1, e2)
        e3 = deepcopy(e1)
        e3._pose = kdl.Frame(kdl.Rotation.RPY(1, 0, 0), kdl.Vector(3, 3, 3))
        self.assertNotEqual(e1, e3)

        # Entity with a volume
        e4 = Entity(
            "dummy",
            None,
            "map",
            pose,
            None,
            {"in": BoxVolume(kdl.Vector(0, 0, 0), kdl.Vector(1, 1, 1))},
            None,
            rospy.Time(),
        )
        e5 = deepcopy(e4)
        self.assertEqual(e4, e5)

    def test_entity_hash(self):
        """
        Two empty entities should have the same hash and should be consistent
        """
        pose = kdl.Frame.Identity()
        e1 = Entity("dummy", None, "map", pose, None, {}, None, rospy.Time())
        e2 = deepcopy(e1)
        self.assertEqual(hash(e1), hash(e2))
        # self.assertEqual(3511217657577979381, hash(e1))  # Strings don't have a persistent hash
        e3 = deepcopy(e1)
        e3._pose = kdl.Frame(kdl.Rotation.RPY(1, 0, 0), kdl.Vector(3, 3, 3))
        self.assertNotEqual(hash(e1), hash(e3))

        # Entity with a volume
        e4 = Entity(
            "dummy",
            None,
            "map",
            pose,
            None,
            {"in": BoxVolume(kdl.Vector(0, 0, 0), kdl.Vector(1, 1, 1))},
            None,
            rospy.Time(),
        )
        e5 = deepcopy(e4)
        self.assertEqual(hash(e4), hash(e5))


#: A person's data as ED writes it (ed_people_recognition's plugin, YAML; lists come as YAML flow lists)
PERSON_DATA = """header:
    seq: 0
    stamp:
        sec: 0
        nsec: 0
    frame_id: map
name: anna
age: 30
gender: 1
gender_confidence: 0.9
posture: sitting
emotion: happy
shirt_colors: [red, blue]
position:
    x: 1.0
    y: 2.0
    z: 0.0
velocity:
    x: 0.0
    y: 0.0
    z: 0.0
reliability: 0.0
tagnames: []
tags: [LWaving, RNotHolding]
pointing_pose:
    position:
        x: 0.0
        y: 0.0
        z: 0.0
    orientation:
        x: 0.0
        y: 0.0
        z: 0.0
        w: 1.0
"""


class TestPersonProperties(unittest.TestCase):
    def person(self, data):
        return from_entity_info(EntityInfo(id="p", type="person", data=data, pose=Pose(orientation=Quaternion(w=1))))

    def test_a_persons_data_becomes_its_properties(self):
        properties = self.person(PERSON_DATA).person_properties
        self.assertEqual(["red", "blue"], properties.shirt_colors)
        self.assertEqual(["LWaving", "RNotHolding"], properties.tags)
        self.assertEqual(("anna", "sitting"), (properties.name, properties.posture))
        self.assertEqual([], properties.failed_properties)  # data from before failed_properties: nothing failed

    def test_what_a_failing_module_did_not_measure(self):
        data = PERSON_DATA.replace("shirt_colors: [red, blue]", "shirt_colors: []\nfailed_properties: [shirt_colors]")
        properties = self.person(data).person_properties
        self.assertEqual(([], ["shirt_colors"]), (properties.shirt_colors, properties.failed_properties))


if __name__ == "__main__":
    unittest.main()
