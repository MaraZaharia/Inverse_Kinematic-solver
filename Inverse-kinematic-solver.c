// This is a inverse kinematics solver (2D), for 2 joint arms. it can provide reachability ranges, and calculate joint angles from Cartesian coordinates. Inverse kinematics find the joint angled needed to reach a certain point.

// Made by Mara

#include <math.h>
#include <stdio.h>
#include <stdbool.h>

// program variables
const double TOLERANCE = 1e-10;
const double PI = 3.14159265358979323846; 
int error = 0;
/* 
Error = 0 (no error)
Error = 1 (r is 0)
Error = 2 (segment lengths are less than or equal to 0)
Error = 3 (symbol or letters were inputted instead of numbers)
Error = 4 (invalid cosine-rule value)
*/

int edge_case = 0;
/* 
0 = no edge case
1 = r is 0 and segment lengths are equal 
*/

// input variables
int accuracy;

// target coordinates
double target_x;
double target_y;

// segment lengths
double segment1_length;
double segment2_length;

// base coordinates
double base_x;
double base_y;

// calculation variables
double r;
double angle_2;
double min_reach;
double max_reach;
bool reachable;
double angle_2_interior;
double alpha;
double beta;
double c;

// output variables
double angle_1_output_con1;
double angle_2_output_con1;

double angle_1_output_con2;
double angle_2_output_con2;

bool validate_segment_lengths(double L1, double L2)
{
    return L1 > 0 && L2 > 0;
}

void reachable_calculate(void) {

    r = sqrt((target_x - base_x) * (target_x - base_x) + (target_y - base_y) * (target_y - base_y));
    printf("\n Distance to target/r  =  %.*lf\n", accuracy, r);

    min_reach = fabs(segment1_length - segment2_length);
    max_reach = segment1_length + segment2_length;

    if (r == 0 && segment1_length == segment2_length) {
        reachable = 1;
        edge_case = 1;
    }
    else if (r > max_reach + TOLERANCE) {
        reachable = 0;
        printf("\n\nError: Target is not reachable, too far from base.");
    }
    else if (r == 0 && segment1_length != segment2_length) {
        reachable = 0;
        error = 1;
        printf("\n\nError: Target is at the base and segment lengths are different. The joint configuration cannot be determined.");
    }
    else if (r < min_reach - TOLERANCE) {
        reachable = 0;
        printf("\n\nError: Target is not reachable, too close to base.");
    }
    else {
        error = 0;
        reachable = 1;
    }

}

void foldedconfig(){
    angle_2_output_con1 = 180.0;
    printf("\n\n Configuration 1: \n\n angle 1: %.*lf° \n angle 2: %.*lf°", accuracy, angle_1_output_con1, accuracy, angle_2_output_con1);
}

void angle2_finder() {

    c = (segment1_length * segment1_length + segment2_length * segment2_length - r * r)
        / (2 * segment1_length * segment2_length);

    if (c < -1 - TOLERANCE || c > 1 + TOLERANCE) {
        error = 4;
        printf("Error: Invalid value for c. The target is unreachable.\n");
        return;
    }
    if (c < -1) {
    c = -1;
   }
   else if (c > 1) {
    c = 1;
   }
        error = 0;
        angle_2_interior = acos(c) * (180.0 / PI);

    angle_2 = 180.0 - angle_2_interior;

    printf("Angle 2  =  %.*lf\n", accuracy, angle_2);

}

void alpha_finder() {

    alpha = atan2(target_y - base_y, target_x - base_x) * (180.0 / PI);

    printf("Alpha  =  %.*lf", accuracy, alpha);
}

void beta_finder(){

 double c_beta;

c_beta = (segment1_length * segment1_length + r * r - segment2_length * segment2_length)
         / (2 * segment1_length * r);

         if (c_beta < -1 - TOLERANCE || c_beta > 1 + TOLERANCE) {
    error = 4;
    printf("Error: Invalid value for c_beta.\n");
    return;
}

if (c_beta < -1) {
    c_beta = -1;
}
else if (c_beta > 1) {
    c_beta = 1;
}

beta = acos(c_beta) * (180.0 / PI);

printf("\nBeta  =  %.*lf", accuracy, beta);
}

void configuration_finder(){

    angle_1_output_con1 = alpha - beta;
    angle_2_output_con1 = fabs(angle_2);

    angle_1_output_con2 = alpha + beta;
    angle_2_output_con2 = angle_2 * -1;

}

int main(void) {

    printf("\n\nThis is an Inverse Kinematics Solver for 2D, 2 Joint Arms\n\n");

    printf("What are your target coordinates? (x, y):  ");
    if (scanf("%lf, %lf", &target_x, &target_y) != 2)
    {
        error = 3;
        printf("Error: Invalid coordinate input.\n");
        return 1;
    }

    printf("What is the length of the first segment?:  ");
    if (scanf("%lf", &segment1_length) != 1)
    {
        error = 3;
        printf("Error: Invalid input. Please enter a number.\n");
        return 1;
    }

    printf("What is the length of the second segment?:  ");
    if (scanf("%lf", &segment2_length) != 1)
    {
        error = 3;
        printf("Error: Invalid input. Please enter a number.\n");
        return 1;
    }

    if (!validate_segment_lengths(segment1_length, segment2_length))
    {
        error = 2;
        printf("Error: Segment lengths must be greater than zero.\n");
        return 1;
    }

    printf("What are the base coordinates? (x, y):  ");
    if (scanf("%lf, %lf", &base_x, &base_y) != 2)
    {
        error = 3;
        printf("Error: Invalid coordinate input.\n");
        return 1;
    }

        printf("What is the accuracy required? (how many decimal places to display):  ");
        if (scanf("%d", &accuracy) != 1)
        {
            error = 3;
            printf("Error: Invalid input. Please enter a number.\n");
            return 1;
        }
        else if (accuracy < 0 || accuracy > 15) {
            printf("\n\nError: Accuracy must be between 0 and 15 decimal places. Please restart program and enter new values.\n\n");
            return 1;
        }

    reachable_calculate();

    if (edge_case == 1) {
        printf("\n\nTarget and base are equal to eachother, there are infinite solutions for angle 1, all are possible.\nPlease input a angle 1 value:  ");
        scanf("%lf", &angle_1_output_con1);
        foldedconfig();
        return 1;
    }
    else if (reachable) {
        angle2_finder();

        if (error == 4) {
            printf("\n\nError: Target is unreachable. Please restart program and enter new values.\n\n");
            return 1;
        }
        else {

            alpha_finder();
            beta_finder();

            if (error == 4) {
             printf("\nError calculating beta. Invalid cosine-rule value.\n");
             return 1;
             }

            configuration_finder();

            printf("\n\n Configuration 1: \n\n angle 1: %.*lf° \n angle 2: %.*lf°", accuracy, angle_1_output_con1, accuracy, angle_2_output_con1);

            printf("\n\n Configuration 2: \n\n angle 1: %.*lf° \n angle 2: %.*lf°\n\n", accuracy, angle_1_output_con2, accuracy, angle_2_output_con2);

        }

    }

    else {
        printf("\n\nThe target is unreachable or unsupported. No configurations available. Please restart program and enter new values.\n\n");
    }

    return 0;
}
