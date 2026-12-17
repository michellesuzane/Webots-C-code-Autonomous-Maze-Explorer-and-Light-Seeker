
/* ---------------- Settings ---------------- */
#define TIME_STEP      32
#define MAX_SPEED      6.28
#define WHEEL_RADIUS   0.0205    /* metres                                */
#define AXLE_LENGTH    0.052     /* distance between the wheels (metres)  */

#define FRONT_LIMIT    200.0     /* front sensor above this = wall ahead  */
#define LEFT_LIMIT     80.0      /* left sensor above this = wall on left */

#define TURN_LIMIT     2.6       /* radians (~150 deg) turned right ...   */
#define TURN_DISTANCE  18        /* ... within this many cm = dead end    */

#define LIGHT_SAMPLES  5         /* light readings averaged at a dead end */
#define MAX_STATIONS   12        /* most dead ends that can be stored     */

/* ---------------- Global variables ---------------- */
WbDeviceTag left_motor, right_motor;
WbDeviceTag left_enc, right_enc;
WbDeviceTag ps[8];                  /* distance sensors                   */
WbDeviceTag ls[8];                  /* light sensors                      */

double station_light[MAX_STATIONS]; /* light at each dead end (round 1)   */
int    num_stations = 0;

int    round_number = 1;            /* 1 = exploring, 2 = going to target */
int    target_station = -1;         /* index of the brightest station     */
int    round2_deadends = 0;         /* dead ends passed in round 2        */
int    parked = 0;                  /* 1 = stopped at the brightest one   */

double heading_at_cm[50];           /* heading at each of the last 50 cm  */
int    last_deadend_cm = -100;      /* where the last dead end was (cm)   */

/* ---------------- Function prototypes ---------------- */
void   init_devices(void);
void   set_speeds(double left, double right);
void   stop_robot(void);
double read_light(void);
double get_heading(void);
int    get_distance_cm(void);
int    turned_around(void);
void   save_station(double light);
int    find_brightest(double lights[], int n);
void   check_round_complete(void);
void   round2_dead_end(double light);
void   follow_wall(void);

/* =====================================================================
   Setup
   ===================================================================== */
void init_devices(void)
{
    char ps_names[8][4] = {"ps0", "ps1", "ps2", "ps3", "ps4", "ps5", "ps6", "ps7"};
    char ls_names[8][4] = {"ls0", "ls1", "ls2", "ls3", "ls4", "ls5", "ls6", "ls7"};
    int i;

    left_motor  = wb_robot_get_device("left wheel motor");
    right_motor = wb_robot_get_device("right wheel motor");
    wb_motor_set_position(left_motor, INFINITY);    /* speed control mode */
    wb_motor_set_position(right_motor, INFINITY);
    stop_robot();

    left_enc  = wb_robot_get_device("left wheel sensor");
    right_enc = wb_robot_get_device("right wheel sensor");
    wb_position_sensor_enable(left_enc, TIME_STEP);
    wb_position_sensor_enable(right_enc, TIME_STEP);

    for (i = 0; i < 8; i++) {
        ps[i] = wb_robot_get_device(ps_names[i]);
        wb_distance_sensor_enable(ps[i], TIME_STEP);
        ls[i] = wb_robot_get_device(ls_names[i]);
        wb_light_sensor_enable(ls[i], TIME_STEP);
    }
    printf("[SETUP] motors, encoders, 8 distance and 8 light sensors ready\n");
}

/* =====================================================================
   Movement
   ===================================================================== */
void set_speeds(double left, double right)
{
    wb_motor_set_velocity(left_motor, left);
    wb_motor_set_velocity(right_motor, right);
}

void stop_robot(void)
{
    set_speeds(0.0, 0.0);
}

/* =====================================================================
   Sensors
   ===================================================================== */
/* Average of all 8 light sensors over LIGHT_SAMPLES steps */
double read_light(void)
{
    double total = 0.0;
    int s, i;

    for (s = 0; s < LIGHT_SAMPLES; s++) {
        wb_robot_step(TIME_STEP);
        for (i = 0; i < 8; i++)
            total = total + wb_light_sensor_get_value(ls[i]);
    }
    return total / (LIGHT_SAMPLES * 8);
}

/* Direction the robot faces (radians). Turning right makes it smaller. */
double get_heading(void)
{
    double l = wb_position_sensor_get_value(left_enc);
    double r = wb_position_sensor_get_value(right_enc);
    return (r - l) * WHEEL_RADIUS / AXLE_LENGTH;
}

/* Total distance driven forward, in whole centimetres */
int get_distance_cm(void)
{
    double l = wb_position_sensor_get_value(left_enc);
    double r = wb_position_sensor_get_value(right_enc);
    return (int)((l + r) / 2.0 * WHEEL_RADIUS * 100.0);
}

/* =====================================================================
   Dead-end detection
   When following the left wall, the robot only turns right by about
   180 degrees within a short distance at the end of a dead end.
   ===================================================================== */
int turned_around(void)
{
    int cm = get_distance_cm();
    double heading = get_heading();
    double old_heading;

    if (cm < 0)                                 /* not started yet       */
        return 0;
    heading_at_cm[cm % 50] = heading;           /* remember this cm      */

    if (cm < TURN_DISTANCE)                     /* not driven far enough */
        return 0;
    if (cm - last_deadend_cm < TURN_DISTANCE)   /* same dead end again   */
        return 0;

    old_heading = heading_at_cm[(cm - TURN_DISTANCE) % 50];
    if (old_heading - heading > TURN_LIMIT) {   /* turned right ~180 deg */
        last_deadend_cm = cm;
        return 1;
    }
    return 0;
}

/* =====================================================================
   Stations
   ===================================================================== */
void save_station(double light)
{
    if (num_stations >= MAX_STATIONS) {
        printf("[ERROR] too many stations, not saved\n");
        return;
    }
    station_light[num_stations] = light;
    printf("[STATION %d] saved | light = %.1f\n", num_stations, light);
    num_stations++;
}

/* Index of the largest value in the array */
int find_brightest(double lights[], int n)
{
    int i;
    int best = 0;
    for (i = 1; i < n; i++) {
        if (lights[i] > lights[best])
            best = i;
    }
    return best;
}

/* Round 1 is complete when the last two dead ends have the same light
   (within 2%) as the first two: the robot is going round again.        */
void check_round_complete(void)
{
    int i;
    double a, b;

    if (num_stations < 4)
        return;

    a = station_light[num_stations - 2];
    b = station_light[num_stations - 1];
    if (fabs(a - station_light[0]) > 0.02 * station_light[0] ||
        fabs(b - station_light[1]) > 0.02 * station_light[1])
        return;

    printf("[ROUND] dead ends are repeating: one full round done\n");
    num_stations = num_stations - 2;            /* drop the two repeats  */

    printf("\n========== FIRST ROUND FINISHED ==========\n");
    printf("Stations found: %d\n", num_stations);
    for (i = 0; i < num_stations; i++)
        printf("  Station %d | light = %8.1f\n", i, station_light[i]);

    target_station = find_brightest(station_light, num_stations);
    printf("[BRIGHTEST] station %d with light %.1f\n",
           target_station, station_light[target_station]);
    printf("[ROUND 2] going round again to stop at station %d\n", target_station);
    printf("==========================================\n\n");

    round_number = 2;
    round2_deadends = 2;                        /* stations 0 and 1 of
                                                   round 2 already passed */
}

/* A dead end in round 2: the dead ends come in the same order as in
   round 1, so count them. Stop at the brightest one (light checked too). */
void round2_dead_end(double light)
{
    int index = round2_deadends % num_stations;
    double best = station_light[target_station];

    round2_deadends++;
    printf("[ROUND 2] dead end = station %d, light = %.1f (looking for station %d, light %.1f)\n",
           index, light, target_station, best);

    if (index == target_station && light >= 0.95 * best) {
        stop_robot();
        parked = 1;
        printf("[ARRIVED] brightest station reached on the second round. Full stop.\n");
    } else if (index == target_station) {
        printf("[WARNING] light does not match the brightest station, carrying on\n");
    }
}

/* =====================================================================
   One step of left-wall following
   ===================================================================== */
void follow_wall(void)
{
    double ps_values[8];
    double light;
    int i, front_obstacle, left_wall;

    for (i = 0; i < 8; i++)
        ps_values[i] = wb_distance_sensor_get_value(ps[i]);

    /* Dead end: the robot just turned round -> measure the light */
    if (turned_around() == 1) {
        stop_robot();
        light = read_light();
        if (round_number == 1) {
            printf("[DEAD END] robot turned around here, light reading = %.1f\n", light);
            save_station(light);
            check_round_complete();
        } else {
            round2_dead_end(light);
            if (parked == 1)
                return;
        }
    }

    front_obstacle = (ps_values[0] > FRONT_LIMIT || ps_values[7] > FRONT_LIMIT);
    left_wall      = (ps_values[5] > LEFT_LIMIT  || ps_values[6] > LEFT_LIMIT);

    if (front_obstacle) {
        /* wall ahead: turn right on the spot */
        set_speeds(0.3 * MAX_SPEED, -0.3 * MAX_SPEED);
    } else if (!left_wall) {
        /* no left wall: smooth forward-left arc to find it */
        set_speeds(0.1 * MAX_SPEED, 0.3 * MAX_SPEED);
    } else {
        /* left wall there and front clear: go straight */
        set_speeds(0.35 * MAX_SPEED, 0.35 * MAX_SPEED);
    }
}

/* =====================================================================
   Main
   ===================================================================== */
int main(void)
{
    wb_robot_init();
    printf("========== CSCI291 MAZE ROBOT START ==========\n");
    init_devices();
    wb_robot_step(TIME_STEP);               /* let the sensors start up  */
    wb_robot_step(TIME_STEP);
    printf("[EXPLORE] starting left-hand wall following\n");

    while (wb_robot_step(TIME_STEP) != -1) {
        if (parked == 1) {                  /* at the brightest station  */
            stop_robot();
            continue;
        }
        follow_wall();
    }

    wb_robot_cleanup();
    return 0;
}
