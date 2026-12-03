#include "mhe_arrival.h"
#include <math.h>
#include <string.h>

static int inverse_spd(const double source[4][4], double inverse[4][4]) {
    double lower[4][4] = {{0}};
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j <= i; ++j) {
            double value = (source[i][j] + source[j][i]) / 2;
            for (int k = 0; k < j; ++k)
                value -= lower[i][k] * lower[j][k];
            if (!isfinite(value))
                return 0;
            if (i == j) {
                if (value <= 0)
                    return 0;
                lower[i][j] = sqrt(value);
            } else
                lower[i][j] = value / lower[j][j];
        }
    for (int col = 0; col < 4; ++col) {
        double y[4], x[4];
        for (int i = 0; i < 4; ++i) {
            double value = i == col ? 1 : 0;
            for (int k = 0; k < i; ++k)
                value -= lower[i][k] * y[k];
            y[i] = value / lower[i][i];
        }
        for (int i = 3; i >= 0; --i) {
            double value = y[i];
            for (int k = i + 1; k < 4; ++k)
                value -= lower[k][i] * x[k];
            x[i] = value / lower[i][i];
            if (!isfinite(x[i]))
                return 0;
            inverse[i][col] = x[i];
        }
    }
    return 1;
}

int MHEArrival_Advance(MHEArrival *arrival, const MHEArrivalFactor *f) {
    if (!arrival || !f)
        return 0;
    double hessian[4][4], covariance[4][4], gradient[4] = {0}, delta[4] = {0};
    memcpy(hessian, arrival->information, sizeof(hessian));
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
            gradient[i] += arrival->information[i][j] * (arrival->mean[j] - f->x[j]);
    for (int measurement = 0; measurement < 2; ++measurement) {
        if (!isfinite(f->r[measurement]) || !isfinite(f->q[measurement]) ||
            f->r[measurement] <= 0 || f->q[measurement] <= 0)
            return 0;
        const int index = 2 * measurement;
        hessian[index][index] += 1 / f->r[measurement];
        gradient[index] += (f->y[measurement] - f->x[index]) / f->r[measurement];
    }
    if (!inverse_spd(hessian, covariance))
        return 0;
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
            delta[i] += covariance[i][j] * gradient[j];

    MHEArrival result;
    double next_covariance[4][4] = {{0}};
    for (int i = 0; i < 4; ++i) {
        result.mean[i] = f->next[i];
        for (int j = 0; j < 4; ++j)
            result.mean[i] += f->A[i][j] * delta[j];
        for (int j = 0; j < 2; ++j)
            result.mean[i] -= f->B[i][j] * f->w[j];
        if (!isfinite(result.mean[i]))
            return 0;
        for (int j = 0; j < 4; ++j) {
            for (int k = 0; k < 4; ++k)
                for (int l = 0; l < 4; ++l)
                    next_covariance[i][j] += f->A[i][k] * covariance[k][l] * f->A[j][l];
            for (int k = 0; k < 2; ++k)
                next_covariance[i][j] += f->B[i][k] * f->q[k] * f->B[j][k];
        }
    }
    if (!inverse_spd(next_covariance, result.information))
        return 0;
    *arrival = result;
    return 1;
}
