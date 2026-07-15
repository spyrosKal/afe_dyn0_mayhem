#ifndef INC_AFE_LIMITERS_H_
#define INC_AFE_LIMITERS_H_

#include <math.h>

#define IMAX_RECOVERY_RATE  10.0f
#define SLOW_TS             5e-4f

typedef struct {
    float derate_threshold;
    float max_threshold;
    float distance;
    float diff;
    float temp;
    float temp_lim_Imax;

} Temp_Limiter_Struct;

typedef struct {
    float igbt_temp_lim_Imax;
    float Imax;

} AFE_Limiters_t;

extern AFE_Limiters_t      lim;
extern Temp_Limiter_Struct temp_lim;

void  Temp_Limiter_Init(AFE_Limiters_t *lim, Temp_Limiter_Struct *temp_lim, float derate_thres, float max_thres);
float Temp_Limiter(Temp_Limiter_Struct *temp_lim, float temperature, float Imax_rated);
float Protection_Limiters(AFE_Limiters_t *lim, Temp_Limiter_Struct *temp_lim, float igbt_temp, float Imax_rated);


#endif /* INC_AFE_LIMITERS_H_ */
