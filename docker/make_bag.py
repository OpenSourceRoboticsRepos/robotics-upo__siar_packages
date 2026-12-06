#!/usr/bin/env python
"""Turn the pickle written by fetch_bag_subset.py into a small rosbag:
  /odom                          nav_msgs/Odometry (wheel odometry, as recorded)
  /tf                            odom -> base_link built from /odom (the recorded
                                 bag has no odom TF; the paper produced it with
                                 rgbd_odom, which needs the full RGB-D streams)
  /up/rgb/image_raw/compressed   sensor_msgs/CompressedImage, original header
                                 (seq/stamp) with empty payload: drives the
                                 repo's fake_detector.py label player
usage: make_bag.py in.pkl out.bag [duration_s]"""
import pickle, struct, sys
import rosbag, rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CompressedImage
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped

d = pickle.load(open(sys.argv[1], 'rb'))
dur = float(sys.argv[3]) if len(sys.argv) > 3 and sys.argv[3] else 1e9
topic = dict((c, v['topic']) for c, v in d['conns'].items())
first = None; n = 0
with rosbag.Bag(sys.argv[2], 'w') as bag:
    for c, s, ns, data in d['msgs']:
        t = rospy.Time(s, ns)
        if first is None: first = t
        if (t - first).to_sec() > dur: break
        if topic[c] == '/odom':
            m = Odometry(); m.deserialize(data)
            m.header.frame_id = 'odom'; m.child_frame_id = 'base_link'
            bag.write('/odom', m, t)
            ts = TransformStamped(); ts.header = m.header; ts.child_frame_id = 'base_link'
            ts.transform.translation.x = m.pose.pose.position.x
            ts.transform.translation.y = m.pose.pose.position.y
            ts.transform.translation.z = m.pose.pose.position.z
            ts.transform.rotation = m.pose.pose.orientation
            bag.write('/tf', TFMessage([ts]), t)
        else:
            seq, ss, sn, fl = struct.unpack_from('<IIIi', data, 0)
            img = CompressedImage(); img.header.seq = seq; img.header.stamp = rospy.Time(ss, sn)
            img.header.frame_id = data[16:16 + fl]; img.format = 'jpeg'
            bag.write(topic[c], img, t)
        n += 1
print('make_bag: wrote %d messages (%.1f s) to %s' % (n, (t - first).to_sec(), sys.argv[2]))
