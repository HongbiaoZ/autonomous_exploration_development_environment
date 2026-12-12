#!/usr/bin/env python3
"""Records the development environment's own metrics (visualizationTools):
/explored_volume (m^3), /traveling_distance (m), /time_duration (s since the vehicle
first moved), /runtime (planner, s; printed in ms), and TARE's /sensor_coverage_planner/exploration_finish.
Prints progress lines and a FINAL line; writes /tmp/demo/status (running|finished|timeout)."""
import os, rospy
from std_msgs.msg import Float32, Bool
from nav_msgs.msg import Odometry

S = dict(vol=0.0, dist=0.0, t=0.0, rt=[], fin=None)

def main():
    rospy.init_node('demo_metrics')
    timeout = float(os.environ.get('TIMEOUT', '2400'))
    period = float(os.environ.get('PRINT_EVERY', '60'))
    stop_on_finish = os.environ.get('MODE', 'tare') == 'tare'
    rospy.Subscriber('/explored_volume', Float32, lambda m: S.__setitem__('vol', m.data))
    rospy.Subscriber('/traveling_distance', Float32, lambda m: S.__setitem__('dist', m.data))
    rospy.Subscriber('/time_duration', Float32, lambda m: S.__setitem__('t', m.data))
    rospy.Subscriber('/runtime', Float32, lambda m: S['rt'].append(m.data * 1000.0))  # TARE publishes seconds
    def fin_cb(m):
        if m.data and S['fin'] is None:
            S['fin'] = (S['t'], S['dist'], S['vol'])
            print('[metrics] TARE exploration_finish at t=%.1fs dist=%.1fm volume=%.0fm3' % S['fin'], flush=True)
    rospy.Subscriber('/sensor_coverage_planner/exploration_finish', Bool, fin_cb)
    wp = []
    if os.environ.get('MODE') == 'waypoint':
        lines = open(os.environ['WAYPOINTS']).read().split('end_header')[1].split('\n')
        wp = [tuple(map(float, l.split())) for l in lines if l.strip()]
        S['wi'] = 0
        def odom_cb(m):
            p = m.pose.pose.position
            if S['wi'] < len(wp):
                x, y, z = wp[S['wi']]
                if ((p.x - x) ** 2 + (p.y - y) ** 2) ** 0.5 < 0.5 and abs(p.z - z) < 5.0:
                    print('[metrics] reached waypoint %d/%d (%.1f, %.1f, %.1f) at t=%.1fs dist=%.1fm volume=%.0fm3' %
                          (S['wi'] + 1, len(wp), x, y, z, S['t'], S['dist'], S['vol']), flush=True)
                    S['wi'] += 1
        rospy.Subscriber('/state_estimation', Odometry, odom_cb)
    status = 'timeout'
    next_print = period
    curve = open('/tmp/demo/curve.csv', 'w'); curve.write('time_s,distance_m,volume_m3\n')
    r = rospy.Rate(1.0)
    last = -1
    while not rospy.is_shutdown():
        r.sleep()
        if int(S['t']) != last:
            last = int(S['t']); curve.write('%.1f,%.2f,%.1f\n' % (S['t'], S['dist'], S['vol'])); curve.flush()
        if S['t'] >= next_print:
            rt = S['rt'][-50:]
            print('[metrics] t=%.0fs dist=%.1fm explored_volume=%.0fm3 planner_runtime=%.0fms' %
                  (S['t'], S['dist'], S['vol'], sum(rt) / len(rt) if rt else -1), flush=True)
            next_print += period
        if stop_on_finish and S['fin'] is not None and S['t'] >= S['fin'][0] + float(os.environ.get('AFTER_FINISH', '0')):
            status = 'finished'; break
        if wp and S['wi'] >= len(wp):
            status = 'finished'; break
        if S['t'] >= timeout:
            break
        if os.path.exists('/tmp/demo/stop'):
            status = 'stopped'; break
    rt = S['rt']
    print('[metrics] FINAL t=%.1fs dist=%.1fm explored_volume=%.0fm3 mean_planner_runtime=%.0fms (n=%d)' %
          (S['t'], S['dist'], S['vol'], sum(rt) / len(rt) if rt else -1, len(rt)), flush=True)
    open('/tmp/demo/status', 'w').write(status)

if __name__ == '__main__':
    main()
