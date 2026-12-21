import os
import pickle
import tempfile
import unittest

import pybullet as bullet
from pybullet_utils import urdfEditor


class TestUrdfEditorJoins(unittest.TestCase):

  def setUp(self):
    self.client = bullet.connect(bullet.DIRECT)
    self.directory = tempfile.TemporaryDirectory()

  def tearDown(self):
    bullet.disconnect(physicsClientId=self.client)
    self.directory.cleanup()

  def makeEditor(self, linkNames, jointName="joint"):
    editor = urdfEditor.UrdfEditor()
    editor.robotName = "test_robot"
    for name in linkNames:
      link = urdfEditor.UrdfLink()
      link.link_name = name
      link.urdf_inertial.origin_xyz = [0, 0, 0]
      link.urdf_inertial.origin_rpy = [0, 0, 0]
      editor.linkNameToIndex[name] = len(editor.urdfLinks)
      editor.urdfLinks.append(link)
    joint = urdfEditor.UrdfJoint()
    joint.joint_name = jointName
    joint.joint_type = bullet.JOINT_FIXED
    joint.parent_name, joint.child_name = linkNames
    joint.link = editor.urdfLinks[1]
    joint.joint_origin_xyz = [0, 0, 1]
    joint.joint_origin_rpy = [0, 0, 0]
    editor.urdfJoints.append(joint)
    return editor

  def join(self, parent, child, parentLinkIndex=0):
    return parent.joinUrdf(child,
                           parentLinkIndex=parentLinkIndex,
                           jointPivotXYZInChild=[0.1, 0.2, 0.3],
                           parentPhysicsClientId=self.client,
                           childPhysicsClientId=self.client)

  def checkRoundTrip(self, editor):
    filename = os.path.join(self.directory.name, "joined.urdf")
    editor.saveUrdf(filename)
    body = bullet.loadURDF(filename, physicsClientId=self.client)
    self.assertEqual(bullet.getNumJoints(body, physicsClientId=self.client),
                     len(editor.urdfJoints))
    actualJoints = {}
    for index in range(bullet.getNumJoints(body, physicsClientId=self.client)):
      info = bullet.getJointInfo(body, index, physicsClientId=self.client)
      if info[16] < 0:
        parentName = bullet.getBodyInfo(body, physicsClientId=self.client)[0]
      else:
        parentName = bullet.getJointInfo(body, info[16], physicsClientId=self.client)[12]
      actualJoints[info[1].decode()] = (parentName.decode(), info[12].decode())
    self.assertEqual(
        actualJoints,
        {joint.joint_name: (joint.parent_name, joint.child_name) for joint in editor.urdfJoints})
    self.assertEqual(len(editor.linkNameToIndex), len(editor.urdfLinks))
    self.assertEqual(len(actualJoints), len(editor.urdfJoints))
    for joint in editor.urdfJoints:
      self.assertIs(joint.link, editor.urdfLinks[editor.linkNameToIndex[joint.child_name]])
    recreated = editor.createMultiBody(physicsClientId=self.client)
    self.assertEqual(bullet.getNumJoints(recreated, physicsClientId=self.client),
                     len(editor.urdfJoints))
    for index, joint in enumerate(editor.urdfJoints):
      info = bullet.getJointInfo(recreated, index, physicsClientId=self.client)
      self.assertEqual(info[16], editor.linkNameToIndex[joint.parent_name] - 1)

  def test_repeated_robot_names_remain_loadable(self):
    parent = self.makeEditor(("base_link", "tool_link"))
    child = self.makeEditor(("base_link", "tool_link"))
    original = pickle.dumps(child)
    self.join(parent, child, parentLinkIndex=1)
    self.join(parent, child, parentLinkIndex=3)
    self.checkRoundTrip(parent)
    self.assertEqual(pickle.dumps(child), original)

  def test_noncolliding_names_are_preserved(self):
    parent = self.makeEditor(("parent_base", "parent_tool"), "parent_joint")
    child = self.makeEditor(("child_base", "child_tool"), "child_joint")
    self.join(parent, child)
    self.assertEqual([link.link_name for link in parent.urdfLinks],
                     ["parent_base", "parent_tool", "child_base", "child_tool"])
    self.assertEqual([joint.joint_name for joint in parent.urdfJoints],
                     ["parent_joint", "joint_dummy1", "child_joint"])
    self.checkRoundTrip(parent)

  def test_imported_suffixes_and_connector_names_are_reserved(self):
    parent = self.makeEditor(("base_link", "tool_link"), "joint")
    child = self.makeEditor(("base_link", "base_link_1"), "joint_dummy1")
    connector = self.join(parent, child)
    self.assertEqual(parent.urdfLinks[2].link_name, "base_link_2")
    self.assertEqual(parent.urdfLinks[3].link_name, "base_link_1")
    self.assertNotEqual(connector.joint_name, "joint_dummy1")
    self.checkRoundTrip(parent)


if __name__ == "__main__":
  unittest.main()
