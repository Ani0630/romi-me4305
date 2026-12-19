(CHECK, FOLLOW, DEPART, TURN_BACK, FOLLOW_NEW,
 GARAGE_ENTER, GARAGE_TURN, GARAGE_DRIVE, GARAGE_REVERSE, GARAGE_EXIT_TURN,
 EXIT_FOLLOW, CUP_TURN, CUP_FOLLOW, CUP_PUSH, CUP_BACK,
 CP3_TURN, CP3_FOLLOW, CP3_ALIGN, ROUTE_FOLLOW, STOP) = range(20)
STAGE_NAMES = ('CHECK', 'FOLLOW', 'DEPART', 'TURN_BACK', 'FOLLOW_NEW',
               'GARAGE_ENTER', 'GARAGE_TURN', 'GARAGE_DRIVE',
               'GARAGE_REVERSE', 'GARAGE_EXIT_TURN', 'EXIT_FOLLOW',
               'CUP_TURN', 'CUP_FOLLOW', 'CUP_PUSH', 'CUP_BACK',
               'CP3_TURN', 'CP3_FOLLOW', 'CP3_ALIGN', 'ROUTE_FOLLOW', 'STOP',
               'CP7_APPROACH', 'CP7_CENTER', 'CP7_STOP', 'CP8_TURN', 'CP8_SETTLE', 'CP8_BACK')
WHITE, LINE, BAR, UNKNOWN = range(4)
SURFACE_NAMES = ('WHITE', 'LINE', 'BAR', 'UNKNOWN')
BAR_CONFIRM_SAMPLES = 3  # consecutive ~20 ms lane-task samples
LANE_HEADER = ('time_s,state,yaw_rad,yaw_rate_rad_s,lateral_m,'
               'forward_m_s,centroid_mm,total_weight,'
               'black_channels,surface,left_setpoint_rad_s,right_setpoint_rad_s')
