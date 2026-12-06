#!/usr/bin/env python
"""Evaluation node: at every hand-labelled 'robot is under manhole k' instant of the
paper's ground-truth file (manhole_detector/test/input_vector_*_ground_truth:
seq_from seq_to manhole_id x y, in the sewer-graph local frame) it records the
error of (a) the amcl_sewer particle-set mean and (b) pure wheel-odometry dead
reckoning started from the same initial pose. Results appended to OUT (tsv)."""
import math, sys
import numpy as np
import rospy
from geometry_msgs.msg import PoseArray
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CompressedImage
from tf.transformations import euler_from_quaternion

rospy.init_node('eval_localization')
gt = np.loadtxt(rospy.get_param('~gt_file'))
out = open(rospy.get_param('~out'), 'w')
x0, y0, a0 = [rospy.get_param('~initial_' + k) for k in 'xya']
st = dict(amcl=None, odom=None, odom0=None, done=set())

def yaw(q): return euler_from_quaternion([q.x, q.y, q.z, q.w])[2]

def pc_cb(m):
    xs = [p.position.x for p in m.poses]; ys = [p.position.y for p in m.poses]
    st['amcl'] = (float(np.mean(xs)), float(np.mean(ys)))
    if st['odom0'] is None and st['odom'] is not None:
        st['odom0'] = st['odom']          # dead reckoning starts with AMCL

def odom_cb(m):
    p = m.pose.pose
    st['odom'] = (p.position.x, p.position.y, yaw(p.orientation))

def dr():
    ox, oy, oa = st['odom0']; x, y, a = st['odom']
    dx, dy = x - ox, y - oy
    lx = math.cos(oa) * dx + math.sin(oa) * dy; ly = -math.sin(oa) * dx + math.cos(oa) * dy
    return (x0 + math.cos(a0) * lx - math.sin(a0) * ly, y0 + math.sin(a0) * lx + math.cos(a0) * ly)

def img_cb(m):
    seq = m.header.seq
    for i, r in enumerate(gt):
        if r[0] <= seq <= r[1] and i not in st['done'] and st['amcl'] and st['odom0']:
            st['done'].add(i)
            ax, ay = st['amcl']; dx, dy = dr()
            ea = math.hypot(ax - r[3], ay - r[4]); eo = math.hypot(dx - r[3], dy - r[4])
            line = '%d\t%d\t%.2f\t%.2f\t%.2f\t%.2f\t%.2f\t%.2f\t%.2f\t%.2f' % (
                i, int(r[2]), r[3], r[4], ax, ay, ea, dx, dy, eo)
            out.write(line + '\n'); out.flush()
            rospy.loginfo('[eval] manhole row %d (id %d, gt %.1f,%.1f): amcl err %.2f m | odom-only err %.2f m',
                          i, int(r[2]), r[3], r[4], ea, eo)

rospy.Subscriber('/amcl_sewer_node/particle_cloud', PoseArray, pc_cb)
rospy.Subscriber('/odom', Odometry, odom_cb)
rospy.Subscriber('/up/rgb/image_raw/compressed', CompressedImage, img_cb)
rospy.spin()
