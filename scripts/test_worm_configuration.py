#!/usr/bin/env python3
"""Verify selective patches preserve vehicle-specific configuration."""
import unittest
from install_worm_odometry import patch_serial
from configure_worm_robot import patch_amcl, AMCL_REFERENCE

class SelectiveConfigurationTests(unittest.TestCase):
    def serial(self):
        scales=''.join('<param name="%s" value="%s"/>'%(k,v) for k,v in [('odom_x_scale',1.02),('odom_y_scale',.93),('odom_z_scale_positive',.81),('odom_z_scale_negative',.82)])
        return '<launch><arg name="controller_port" default="/dev/custom"/>'+scales+'<node if="$(arg use_witmotion_imu)" pkg="my_minimal_nodes" type="my_minimal_nodes_node" name="witmotion_imu"><param name="serial_port" value="/dev/custom_imu"/></node></launch>'
    def test_preserve_per_car_scales_and_devices(self):
        s=patch_serial(self.serial())
        for value in ['1.02','.93','.81','.82','/dev/custom','/dev/custom_imu']:
            self.assertIn(value,s)
        self.assertIn('witmotion_fresh.py',s)
    def test_repeat_preserves_manual_calibration(self):
        s=patch_serial(self.serial()).replace('value="1.02"','value="1.06"')
        self.assertEqual(patch_serial(s),s)
    def test_worm1_profile_is_explicit_and_repeatable(self):
        s=patch_serial(self.serial(),'worm1')
        self.assertIn('value="0.978"',s)
        self.assertIn('value="0.719"',s)
        self.assertEqual(patch_serial(s,'worm1'),s)
    def test_unknown_imu_shape_fails(self):
        with self.assertRaises(ValueError):patch_serial('<launch/>')
    def test_amcl_preserves_frame_and_initial_pose(self):
        s='<launch><!-- <param name="odom_model_type" value="diff"/> --><param name="base_frame_id" value="robot_3/custom_base"/><param name="initial_pose_x" value="7.5"/>'+''.join('<param name="%s" value="old"/>'%k for k in AMCL_REFERENCE)+'</launch>'
        out=patch_amcl(s)
        self.assertIn('robot_3/custom_base',out);self.assertIn('7.5',out)
        self.assertEqual(patch_amcl(out),out)

if __name__=='__main__':unittest.main()
