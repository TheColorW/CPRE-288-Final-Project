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
    while (deg >= 360.0f) deg -= 360.0f;
    while (deg < 0.0f)    deg += 360.0f;
    return deg;
}

float angle_diff_deg(float target_deg, float current_deg)
{
    float err = target_deg - current_deg;
    while (err > 180.0f)  err -= 360.0f;
    while (err < -180.0f) err += 360.0f;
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
    

    //Check lightest material first - white wall 

    if(frontLeftCliff > 2500 || frontRightCliff > 2500){
        return 4;
    }if(leftCliff > 2500){
        return 2;
    }if(rightCliff > 2500){
        return 3;
    }

    //check if a destination value
        if (leftCliff > 600 && leftCliff < 1300 || frontLeftCliff  > 600 && frontLeftCliff  < 1300||
             frontRightCliff > 600 && frontRightCliff < 1300  || rightCliff > 600 && rightCliff <1300)
    {
        return 8;
    }
    // Black holes
    if (frontLeftCliff < 200|| frontRightCliff < 200){
        return 7;
    }if (leftCliff < 200){
        return 5;
    }if (rightCliff < 200){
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

double move_backward(oi_t *sensor, double centimeters, int speed)// ===========================DONE EXCEPT CHECK -ABS()
{
    int back_speed = -abs(speed);
    double sum= 0.0;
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

    double prev_heading = (double)get_imu_heading();
    double current_heading = prev_heading;
    double imu_cw_deg = 0.0;
    double target_deg = (double)degrees - 2.0; // Accounts for overshoot
    double enc_cw_deg = 0.0;


    while (imu_cw_deg < target_deg)
    {

        if(imu_cw_deg > .75*target_deg){
            oi_setWheels(-20,20);
        }
        oi_update(sensor);
        //enc_cw_deg += sensor->angle;
            // changed line below for compass check. (compass reading is always positive and wheel angle could be negative so
            // I made the wheel angle always positive for testing purposes to ensure compass works.
        enc_cw_deg -+ sensor->angle;
        current_heading = (double)get_imu_heading();

        double step = current_heading - prev_heading;
        if (step < -180.0f) step += 360.0f;
        if (step >  180.0f) step -= 360.0f;

        imu_cw_deg += step;
        prev_heading = current_heading;
        //turned_deg = imu_cw_deg;

    }

    oi_setWheels(0, 0); // Stop when complete
    timer_waitMillis(80);
//    double curr_head = (double)get_imu_heading();
//    lcd_printf("Turn CW: %5.1f deg\nEnc: %5.1f\nCURR %5.1f", imu_cw_deg, enc_cw_deg,curr_head);

}

// void turn_anticlockwise(oi_t *sensor, int degrees)
// {
//     turn_by_degrees(sensor, -(float)abs(degrees), 0, 0);
// }

void turn_anticlockwise(oi_t *sensor, int degrees)
{

    double prev_heading = (double)get_imu_heading();
    double current_heading = prev_heading;
    double imu_ccw_deg = 0.0;
    double target_deg = (double)degrees - 2.0; // Accounts for motor coasting overshoot

    oi_setWheels(75, -75); // Right wheel forward, left wheel backward = CCW

    while (imu_ccw_deg < target_deg)
    {
        if(imu_ccw_deg > .75*target_deg){
            oi_setWheels(20, -20);
        }

        current_heading = (double)get_imu_heading();

        double step = current_heading - prev_heading;
        if (step < -180.0) step += 360.0;
        if (step >  180.0) step -= 360.0;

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
        turn_clockwise(sensor, (int)(err + 0.5f));
    }
    else if (err < -1.0f)
    {
        turn_anticlockwise(sensor, (int)(-err + 0.5f));
    }
}


double move_forward_to_stop(oi_t *sensor, double centimeters, int speed, float *drift)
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
        float raw_cw = (float)(-sensor->angle);
        if (drift != 0)
        {
            *drift += raw_cw;
        }

        int hazard = check_hazards(sensor);
            if (hazard != MOVE_FLAG_NONE)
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



//========================================================================================
//This is a move_forward function that uses the flags I set to stop when it reaches a stop criteria and updates what needs to happen

// double move_forward_until_stop(oi_t *sensor, double centimeters, int speed)
// {
//     return move_forward_tracked(sensor, centimeters, speed, 0, 0);
// }

// // =========================================================================
// // Encoder-Primary Turn with Two-Stage Speed + IMU Redundancy
// // =========================================================================

// float turn_by_degrees(oi_t *sensor, float delta_cw_deg,
//                       float *out_enc_deg, float *out_imu_deg)
// {
//     // Wrap requested delta to shortest turn in [-180, +180]
//     while (delta_cw_deg > 180.0f)  delta_cw_deg -= 360.0f;
//     while (delta_cw_deg < -180.0f) delta_cw_deg += 360.0f;

//     float target_abs = fabsf(delta_cw_deg);
//     if (target_abs < 1.5f)
//     {
//         if (out_enc_deg) *out_enc_deg = 0.0f;
//         if (out_imu_deg) *out_imu_deg = 0.0f;
//         return 0.0f;
//     }

//     int is_cw = (delta_cw_deg > 0.0f) ? 1 : 0;
//     float scale = is_cw ? cal_angle_scale_cw : cal_angle_scale_ccw;

//     float imu_start = 0.0f;
//     int imu_ok_start = imu_read_heading_safe(&imu_start);

//     oi_update(sensor); // Flush stale encoder angle

//     float turned_cw_deg = 0.0f;
//     // Stop TURN_COAST_LEAD_DEG early so chassis stopping coast lands right on target
//     float stop_at_deg = (target_abs > (TURN_COAST_LEAD_DEG + 3.0f))
//                         ? (target_abs - TURN_COAST_LEAD_DEG)
//                         : (target_abs * 0.65f);
//     int stalled_ticks = 0;
//     int ticks = 0;

//     while (fabsf(turned_cw_deg) < stop_at_deg && ticks < 350)
//     {
//         float remaining = stop_at_deg - fabsf(turned_cw_deg);
//         // Two-stage speed minimizes stopping overshoot
//         int16_t spd = (remaining > 18.0f) ? 100 : 40;

//         if (is_cw)
//         {
//             // CW: right wheel back, left wheel forward
//             oi_setWheels(-spd, spd);
//         }
//         else
//         {
//             // CCW: right wheel forward, left wheel back
//             oi_setWheels(spd, -spd);
//         }

//         oi_update(sensor);
//         ticks++;

//         // open_interface.c: sensor->angle is positive CCW, negative CW
//         float step_cw = (float)(-sensor->angle) * scale;
//         turned_cw_deg += step_cw;

//         if (fabsf(step_cw) < 0.05f)
//         {
//             stalled_ticks++;
//             if (stalled_ticks > 40) // ~1 second with zero wheel turn -> stuck
//             {
//                 uart_sendStr("WARN_TURN_STALL\r\n");
//                 break;
//             }
//         }
//         else
//         {
//             stalled_ticks = 0;
//         }
//     }

//     oi_setWheels(0, 0);
//     timer_waitMillis(120); // Let chassis settle

//     // Capture any tiny coasting after wheels stop
//     oi_update(sensor);
//     turned_cw_deg += (float)(-sensor->angle) * scale;

//     // IMU redundancy cross-check (never overrides if IMU jumped!)
//     float imu_end = 0.0f;
//     float imu_delta_cw = turned_cw_deg;
//     float final_cw_deg = turned_cw_deg;

//     if (imu_ok_start && imu_read_heading_safe(&imu_end))
//     {
//         imu_delta_cw = angle_diff_deg(imu_end, imu_start);
//         float diff = fabsf(imu_delta_cw - turned_cw_deg);

//         if (diff <= IMU_MAX_AGREE_DIFF_DEG && cal_imu_blend > 0.0f)
//         {
//             // IMU agrees reasonably with encoders -> gently blend as redundancy
//             final_cw_deg = turned_cw_deg + cal_imu_blend * (imu_delta_cw - turned_cw_deg);
//         }
//         else if (diff > IMU_MAX_AGREE_DIFF_DEG)
//         {
//             char buf[72];
//             sprintf(buf, "IMU_IGNORED enc:%.1f imu:%.1f\r\n", turned_cw_deg, imu_delta_cw);
//             uart_sendStr(buf);
//         }
//     }

//     if (out_enc_deg) *out_enc_deg = turned_cw_deg;
//     if (out_imu_deg) *out_imu_deg = imu_delta_cw;
//     return final_cw_deg;
// }

// // =========================================================================
// // Encoder-Primary Straight Drive with Per-Tick Odometry + IMU Drift Check
// // =========================================================================

// double move_forward_tracked(oi_t *sensor, double centimeters, int speed,
//                             odom_step_cb_t on_step, float *out_imu_drift_deg)
// {
//     double sum_mm = 0.0;
//     double target_mm = centimeters * (double)cal_mm_per_cm;
//     float imu_start = 0.0f;
//     int imu_ok_start = imu_read_heading_safe(&imu_start);

//     flag = MOVE_FLAG_NONE;
//     oi_update(sensor); // Flush stale deltas

//     // Ramp down near end for accurate stopping distance
//     oi_setWheels(speed, speed);

//     while (sum_mm < target_mm)
//     {
//         double rem_cm = (target_mm - sum_mm) / (double)cal_mm_per_cm;
//         int cur_speed = (rem_cm < 8.0 && speed > 70) ? 70 : speed;
//         oi_setWheels(cur_speed, cur_speed);

//         oi_update(sensor);
//         double step_mm = sensor->distance;
//         sum_mm += step_mm;

//         // Track tiny wheel-encoder heading drift during straight segments
//         float raw_cw = (float)(-sensor->angle);
//         float scale = (raw_cw >= 0.0f) ? cal_angle_scale_cw : cal_angle_scale_ccw;
//         float step_cw_deg = raw_cw * scale;

//         if (on_step != 0 && (step_mm != 0.0 || step_cw_deg != 0.0f))
//         {
//             on_step((float)(step_mm / (double)cal_mm_per_cm), step_cw_deg);
//         }

//         int hazard = check_hazards(sensor);
//         if (hazard != MOVE_FLAG_NONE)
//         {
//             flag = hazard;
//             break;
//         }
//     }

//     oi_setWheels(0, 0);
//     timer_waitMillis(80);

//     // Capture small coasting distance after stopping
//     oi_update(sensor);
//     if (sensor->distance != 0.0)
//     {
//         sum_mm += sensor->distance;
//         if (on_step != 0)
//         {
//             float raw_cw = (float)(-sensor->angle);
//             float scale = (raw_cw >= 0.0f) ? cal_angle_scale_cw : cal_angle_scale_ccw;
//             on_step((float)(sensor->distance / (double)cal_mm_per_cm), raw_cw * scale);
//         }
//     }

//     float imu_end = 0.0f;
//     float drift = 0.0f;
//     if (imu_ok_start && imu_read_heading_safe(&imu_end))
//     {
//         drift = angle_diff_deg(imu_end, imu_start);
//     }
//     if (out_imu_drift_deg) *out_imu_drift_deg = drift;

//     return sum_mm / (double)cal_mm_per_cm;
// }

// double move_backward_tracked(oi_t *sensor, double centimeters, int speed,
//                              odom_step_cb_t on_step)
// {
//     int back_speed = -abs(speed);
//     double sum_mm = 0.0;
//     double target_mm = centimeters * (double)cal_mm_per_cm;

//     oi_update(sensor);
//     oi_setWheels(back_speed, back_speed);

//     while (fabs(sum_mm) < target_mm)
//     {
//         oi_update(sensor);
//         double step_mm = sensor->distance; // Negative when reversing
//         sum_mm += fabs(step_mm);

//         float raw_cw = (float)(-sensor->angle);
//         float scale = (raw_cw >= 0.0f) ? cal_angle_scale_cw : cal_angle_scale_ccw;
//         float step_cw_deg = raw_cw * scale;

//         if (on_step != 0 && (step_mm != 0.0 || step_cw_deg != 0.0f))
//         {
//             on_step(-(float)(fabs(step_mm) / (double)cal_mm_per_cm), step_cw_deg);
//         }
//     }

//     oi_setWheels(0, 0);
//     timer_waitMillis(80);
//     oi_update(sensor);
//     return sum_mm / (double)cal_mm_per_cm;
// }
