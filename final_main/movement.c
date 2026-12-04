/*
 *   movement.c
 *
 *   Created on: Aug 25, 2026
 *   Updated on: Nov 22, 2026
 *      Authors: carlos28, jfr72506, gm3vf, jjaritz
 *
 *   Wheel encoders are the primary driver for distance and turns.
 *   BNO055 (in gyro-only IMUPLUS mode 0x08) acts as a non-blocking
 *   redundancy / sanity check and stall detector.
 */

//MOVE_FLAG_NONE        0
//MOVE_FLAG_BUMP_LEFT   1
//MOVE_FLAG_WALL_LEFT   2
//MOVE_FLAG_WALL_RIGHT  3
//MOVE_FLAG_WALL_FRONT  4
//MOVE_FLAG_HOLE_LEFT   5
//MOVE_FLAG_HOLE_RIGHT  6
//MOVE_FLAG_HOLE_FRONT  7
//MOVE_FLAG_DESTINATION 8
//MOVE_FLAG_BUMP_RIGHT  9
//MOVE_FLAG_BUMP_BOTH   10
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include "Timer.h"
#include "lcd.h"
#include "uart.h"
#include "bno055.h"
#include "init_imu.h"
#include "movement.h"

volatile int flag = MOVE_FLAG_NONE;

// Live-tunable calibration parameters (unused)
// float cal_mm_per_cm       = DEFAULT_MM_PER_CM_CAL;
// float cal_angle_scale_cw  = DEFAULT_ANGLE_SCALE_CW;
// float cal_angle_scale_ccw = DEFAULT_ANGLE_SCALE_CCW;
// float cal_imu_blend       = DEFAULT_IMU_BLEND;
// int   imu_enabled         = 1;

float normalize_deg(float deg)
{
    while (deg >= 360.0f)
        deg -= 360.0f;
    while (deg < 0.0f)
        deg += 360.0f;
    return deg;
}

float angle_diff_deg(float target_deg, float current_deg)
{
    float err = target_deg - current_deg;
    while (err > 180.0f)
        err -= 360.0f;
    while (err < -180.0f)
        err += 360.0f;
    return err;
}

// int imu_read_heading_safe(float *out_deg)//==============================GET RID OF THIS
// {
//     if (!imu_enabled || out_deg == 0)
//     {
//         return 0;
//     }
//     float h = 0.0f;
//     if (bno055_convert_float_euler_h_deg(&h) != 0)
//     {
//         return 0;
//     }
//     // Reject NaN or out-of-range garbage values
//     if (h != h || h < -360.0f || h > 720.0f)
//     {
//         return 0;
//     }
//     *out_deg = normalize_deg(h);
//     return 1;
// }

static int check_hazards(oi_t *sensor)
{
    int leftCliff = sensor->cliffLeftSignal;
    int frontLeftCliff = sensor->cliffFrontLeftSignal;
    int rightCliff = sensor->cliffRightSignal;
    int frontRightCliff = sensor->cliffFrontRightSignal;

    //Physical bumpers
    if (sensor->bumpLeft && sensor->bumpRight)
    {
        return 10;
    }
    if (sensor->bumpLeft)
    {
        return 1;
    }
    if (sensor->bumpRight)
    {
        return 9;
    }

    //check if a destination value
    if (leftCliff > 2700 && frontLeftCliff > 2700 && frontRightCliff > 2700
            && rightCliff > 2700)
    {
        flag = 8;
        return 8;
    }

    //Check lightest material first - white wall 

    if (frontLeftCliff > 2500 || frontRightCliff > 2500)
    {
        return 4;
    }
    if (leftCliff > 2500)
    {
        return 2;
    }
    if (rightCliff > 2500)
    {
        return 3;
    }

    // Black holes
    if (frontLeftCliff < 200 || frontRightCliff < 200)
    {
        return 7;
    }
    if (leftCliff < 200)
    {
        return 5;
    }
    if (rightCliff < 200)
    {
        return 6;
    }

    return 0;
}

//====================================================================================================Below is done

double move_forward(oi_t *sensor, double centimeters, int speed) // ======================DONE =================
{
    double sum = 0.0;
    double adj_centimeters = (centimeters * 10.0 - 1.5 * centimeters);

    oi_update(sensor);
    oi_setWheels(speed, speed);

    while (sum < adj_centimeters)
    {
        oi_update(sensor);
        sum += sensor->distance;
        if (sensor->bumpLeft || sensor->bumpRight)
        {
            break;
        }
    }

    oi_setWheels(0, 0);
    return sum / 8.5;
}

double move_backward(oi_t *sensor, double centimeters, int speed) // ===========================DONE EXCEPT CHECK -ABS()
{
    int back_speed = -abs(speed);
    double sum = 0.0;
    double adj_centimeters = ((centimeters * 10) - 10.0);

    oi_update(sensor);
    oi_setWheels(back_speed, back_speed);

    while (fabs(sum) < adj_centimeters)
    {
        oi_update(sensor);
        sum += fabs(sensor->distance);
    }

    oi_setWheels(0, 0);
    return (adj_centimeters > 0.0) ? (sum / adj_centimeters) * centimeters : 0.0;
}

//void turn_clockwise(oi_t *sensor, int degrees)
//{
//    turn_by_degrees(sensor, (float)abs(degrees), 0, 0);
//}

void turn_clockwise(oi_t *sensor, int degrees)
{
    oi_update(sensor);

    oi_setWheels(-75, 75);

    double prev_heading = (double) get_imu_heading();
    double current_heading = prev_heading;
    double imu_cw_deg = 0.0;
    double target_deg = (double) degrees - 2.0; // Accounts for overshoot
    double enc_cw_deg = 0.0;

    while (imu_cw_deg < target_deg)
    {

        if (imu_cw_deg > .75 * target_deg)
        {
            oi_setWheels(-20, 20);
        }
        oi_update(sensor);
        //enc_cw_deg += sensor->angle;
        // changed line below for compass check. (compass reading is always positive and wheel angle could be negative so
        // I made the wheel angle always positive for testing purposes to ensure compass works.
        enc_cw_deg -= sensor->angle;
        current_heading = (double) get_imu_heading();

        double step = current_heading - prev_heading;
        if (step < -180.0f)
            step += 360.0f;
        if (step > 180.0f)
            step -= 360.0f;

        imu_cw_deg += step;
        prev_heading = current_heading;
        //turned_deg = imu_cw_deg;

    }

    oi_setWheels(0, 0); // Stop when complete
    timer_waitMillis(80);
//    double curr_head = (double)get_imu_heading();
//    lcd_printf("Turn CW: %5.1f deg\nEnc: %5.1f\nCURR %5.1f", imu_cw_deg, enc_cw_deg,curr_head);

}

void turn_anticlockwise(oi_t *sensor, int degrees)
{

    double prev_heading = (double) get_imu_heading();
    double current_heading = prev_heading;
    double imu_ccw_deg = 0.0;
    double target_deg = (double) degrees - 2.0; // Accounts for motor coasting overshoot

    oi_setWheels(75, -75); // Right wheel forward, left wheel backward = CCW

    while (imu_ccw_deg < target_deg)
    {
        if (imu_ccw_deg > .75 * target_deg)
        {
            oi_setWheels(20, -20);
        }

        current_heading = (double) get_imu_heading();

        double step = current_heading - prev_heading;
        if (step < -180.0)
            step += 360.0;
        if (step > 180.0)
            step -= 360.0;

        imu_ccw_deg -= step; // Heading decreases when turning counter-clockwise
        prev_heading = current_heading;
    }

    oi_setWheels(0, 0);
    timer_waitMillis(80);
    //lcd_printf("CCW: %5.1f deg", imu_ccw_deg);
}

void turn_to_angle(oi_t *sensor, int degrees)
{
    if (degrees < 90)
    {
        turn_clockwise(sensor, 90 - degrees);
    }
    else if (degrees > 90)
    {
        turn_anticlockwise(sensor, degrees - 90);
    }
}

void turn_to_compass_heading(oi_t *sensor, float target_deg)
{
    float current_deg = get_imu_heading();
    float err = angle_diff_deg(target_deg, current_deg);

    if (err > 1.0f)
    {
        turn_clockwise(sensor, (int) (err + 0.5f));
    }
    else if (err < -1.0f)
    {
        turn_anticlockwise(sensor, (int) (-err + 0.5f));
    }
}

double move_forward_to_stop(oi_t *sensor, double centimeters, int speed,
                            float *drift)
{
    double sum = 0.0;
    double adj_centimeters = (centimeters * 10.0 - 1.5 * centimeters);

    flag = MOVE_FLAG_NONE;
    if (drift != 0)
    {
        *drift = 0.0f;
    }

    oi_update(sensor);
    oi_setWheels(speed, speed);

    while (sum < adj_centimeters)
    {
        oi_update(sensor);
        sum += sensor->distance;
        float raw_cw = (float) (-sensor->angle);
        if (drift != 0)
        {
            *drift += raw_cw;
        }

        int hazard = check_hazards(sensor);
        if (hazard != 0 && hazard != 8)
        {
            flag = hazard;
            break;
        }
    }

    oi_setWheels(0, 0);
    return sum / 8.5;
}

//======================================================================================================================================================

void go_around(oi_t *sensor_data, int direction) // Do we need this anymore????? NO but I will keep it to retain compiling errors- might remove later
{
    timer_waitMillis(200);
    move_backward(sensor_data, 15, 140);
    timer_waitMillis(200);

    if (direction == 0)
    {
        turn_clockwise(sensor_data, 90);
        timer_waitMillis(200);
        move_forward(sensor_data, 35, 140);
        timer_waitMillis(200);
        turn_anticlockwise(sensor_data, 90);
    }
    else
    {
        turn_anticlockwise(sensor_data, 90);
        timer_waitMillis(200);
        move_forward(sensor_data, 35, 140);
        timer_waitMillis(200);
        turn_clockwise(sensor_data, 90);
    }
    timer_waitMillis(200);
}
