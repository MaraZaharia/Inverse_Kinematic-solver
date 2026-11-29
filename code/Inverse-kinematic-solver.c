#include <math.h>
#include <stdbool.h>

#define PI 3.14159265358979323846
#define TOLERANCE 1e-10

// Results returned to Python
typedef struct {
    bool reachable;
    int error;
    int edge_case;

    double angle1_config1;
    double angle2_config1;

    double angle1_config2;
    double angle2_config2;

} IKResult;


// Error codes:
// 0 = No error
// 1 = Target at base, unequal segment lengths
// 2 = Invalid segment lengths
// 3 = Invalid numerical input
// 4 = Invalid cosine-rule value
// 5 = Target unreachable


IKResult solve_ik(
    double tx, double ty,
    double bx, double by,
    double L1, double L2
) {

    IKResult result = {0};

    // Initialise output values
    result.reachable = false;
    result.error = 0;
    result.edge_case = 0;

    // Validate inputs
    if (!isfinite(tx) || !isfinite(ty) ||
        !isfinite(bx) || !isfinite(by) ||
        !isfinite(L1) || !isfinite(L2)) {

        result.error = 3;
        return result;
    }

    if (L1 <= 0 || L2 <= 0) {
        result.error = 2;
        return result;
    }

    // Calculate distance from base to target
    double dx = tx - bx;
    double dy = ty - by;

    double r = hypot(dx, dy);

    // Calculate reachability range
    double min_reach = fabs(L1 - L2);
    double max_reach = L1 + L2;

    // Edge case: target is at base
    if (r <= TOLERANCE && fabs(L1 - L2) <= TOLERANCE) {

        result.reachable = true;
        result.edge_case = 1;

        result.angle1_config1 = 0.0;
        result.angle2_config1 = 180.0;

        result.angle1_config2 = 0.0;
        result.angle2_config2 = 180.0;

        return result;
    }

    // Target at base, unequal lengths
    if (r <= TOLERANCE) {
        result.error = 1;
        return result;
    }

    // Target too far away
    if (r > max_reach + TOLERANCE) {
        result.error = 5;
        return result;
    }

    // Target too close
    if (r < min_reach - TOLERANCE) {
        result.error = 5;
        return result;
    }

    // Calculate angle 2 using cosine rule
    double c = (L1 * L1 + L2 * L2 - r * r)
             / (2.0 * L1 * L2);

    if (c < -1.0 - TOLERANCE || c > 1.0 + TOLERANCE) {
        result.error = 4;
        return result;
    }

    // Clamp small floating-point errors
    if (c < -1.0) c = -1.0;
    if (c > 1.0) c = 1.0;

    double angle2_interior = acos(c) * (180.0 / PI);

    double angle2 = 180.0 - angle2_interior;

    // Calculate alpha
    double alpha = atan2(dy, dx) * (180.0 / PI);

    // Calculate beta using cosine rule
    double c_beta = (L1 * L1 + r * r - L2 * L2)
                  / (2.0 * L1 * r);

    if (c_beta < -1.0 - TOLERANCE ||
        c_beta > 1.0 + TOLERANCE) {

        result.error = 4;
        return result;
    }

    if (c_beta < -1.0) c_beta = -1.0;
    if (c_beta > 1.0) c_beta = 1.0;

    double beta = acos(c_beta) * (180.0 / PI);

    // Calculate both configurations
    result.angle1_config1 = alpha - beta;
    result.angle2_config1 = angle2;

    result.angle1_config2 = alpha + beta;
    result.angle2_config2 = -angle2;

    result.reachable = true;
    result.error = 0;

    return result;
}
