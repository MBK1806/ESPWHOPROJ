#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "audio_features.hpp"
#include "dsps_fft2r.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <cmath>
#include <algorithm>
static constexpr int N=2048, H=512, B=N/2+1;
static constexpr float DF=22050.0f/N;
static float *fft=nullptr, *win=nullptr, *mag=nullptr;
bool audio_features_init() {
    if (fft && win && mag) return true;
    if (dsps_fft2r_init_fc32(nullptr,N)!=ESP_OK) return false;
    fft=(float*)heap_caps_malloc(2*N*sizeof(float),MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT);
    win=(float*)heap_caps_malloc(N*sizeof(float),MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
    mag=(float*)heap_caps_malloc(B*sizeof(float),MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
    if (!fft || !win || !mag) { heap_caps_free(fft); heap_caps_free(win); heap_caps_free(mag); fft=win=mag=nullptr; dsps_fft2r_deinit_fc32(); return false; }
    for(int j=0;j<N;j++) win[j]=0.5f-0.5f*cosf(6.283185307179586f*j/N);
    return true;
}
bool audio_spectral_features(const int16_t *pcm,float out[10]) {
    if(!pcm || !out || !fft || !win || !mag) return false;
    double sums[5]={}, squares[5]={};
    constexpr int frames=1+AUDIO_SAMPLES/H;
    for(int t=0;t<frames;t++) {
        double energy=0; int crossings=0; bool previous=false;
        for(int j=0;j<N;j++) {
            int i=t*H+j-N/2;
            float x=(i>=0 && i<AUDIO_SAMPLES)?pcm[i]/32768.0f:0.0f;
            energy+=x*x; fft[2*j]=x*win[j]; fft[2*j+1]=0;
            bool negative=pcm[std::max(0,std::min(AUDIO_SAMPLES-1,i))]<0;
            if(j && negative!=previous) crossings++;
            previous=negative;
        }
        if(dsps_fft2r_fc32(fft,N)!=ESP_OK || dsps_bit_rev_fc32(fft,N)!=ESP_OK) return false;
        double total=0, weighted=0;
        for(int k=0;k<B;k++) { mag[k]=hypotf(fft[2*k],fft[2*k+1]); total+=mag[k]; weighted+=mag[k]*(k*DF); }
        double centroid=total>0?weighted/total:0, variance=0, cumulative=0, rolloff=0;
        bool found=false;
        for(int k=0;k<B;k++) {
            double d=k*DF-centroid; variance+=mag[k]*d*d; cumulative+=mag[k];
            if(!found && cumulative>=0.85*total) { rolloff=k*DF; found=true; }
        }
        double values[5]={centroid,total>0?sqrt(variance/total):0,rolloff,(double)crossings/N,sqrt(energy/N)};
        for(int k=0;k<5;k++) { sums[k]+=values[k]; squares[k]+=values[k]*values[k]; }
        vTaskDelay(1);
    }
    for(int k=0;k<5;k++) { double m=sums[k]/frames; out[2*k]=m; out[2*k+1]=sqrt(std::max(0.0,squares[k]/frames-m*m)); }
    return true;
}
