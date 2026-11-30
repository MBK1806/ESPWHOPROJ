#include "audio_features.hpp"
#include "dsps_fft2r.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <cmath>
#include <algorithm>
#include "audio_tables.hpp"
#include <cstdio>
static constexpr int T=216, M=128;
static float *power=nullptr,*mel=nullptr,*peaks=nullptr,*freqs=nullptr;
static constexpr int N=2048, H=512, B=N/2+1;
static constexpr float DF=22050.0f/N;
static float *fft=nullptr, *win=nullptr, *mag=nullptr;
// Explicit complex radix-2 FFT, natural-order output.
static void reference_fft(float *a) {
    for (unsigned i=1,j=0;i<N;i++) {
        unsigned bit=N>>1;
        for (;j&bit;bit>>=1) j^=bit;
        j^=bit;
        if(i<j){std::swap(a[2*i],a[2*j]);std::swap(a[2*i+1],a[2*j+1]);}
    }
    for(int len=2;len<=N;len*=2){
        for(int j=0;j<len/2;j++){
            float angle=-6.283185307179586f*j/len;
            float wr=cosf(angle),wi=sinf(angle);
            for(int i=j;i<N;i+=len){
                int k=i+len/2;
                float r=wr*a[2*k]-wi*a[2*k+1], im=wr*a[2*k+1]+wi*a[2*k];
                float ur=a[2*i],ui=a[2*i+1];
                a[2*i]=ur+r;a[2*i+1]=ui+im;
                a[2*k]=ur-r;a[2*k+1]=ui-im;
            }
        }
    }
}
bool audio_features_init() {
    if (fft && win && mag && power && mel && peaks && freqs) return true;
    if (dsps_fft2r_init_fc32(nullptr,N)!=ESP_OK) return false;
    fft=(float*)heap_caps_malloc(2*N*sizeof(float),MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT);
    win=(float*)heap_caps_malloc(N*sizeof(float),MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
    mag=(float*)heap_caps_malloc(B*sizeof(float),MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
    power=(float*)heap_caps_malloc(T*B*sizeof(float),MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
    mel=(float*)heap_caps_malloc(T*M*sizeof(float),MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
    peaks=(float*)heap_caps_malloc(T*360*sizeof(float),MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
    freqs=(float*)heap_caps_malloc(T*360*sizeof(float),MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
    if (!fft || !win || !mag || !power || !mel || !peaks || !freqs) { heap_caps_free(power); heap_caps_free(mel); heap_caps_free(peaks); heap_caps_free(freqs); power=mel=peaks=freqs=nullptr; heap_caps_free(fft); heap_caps_free(win); heap_caps_free(mag); fft=win=mag=nullptr; dsps_fft2r_deinit_fc32(); return false; }
    for(int j=0;j<N;j++) win[j]=0.5f-0.5f*cosf(6.283185307179586f*j/N);
    return true;
}
bool audio_all_features(const int16_t *pcm,float out[62]) {
    if(!pcm || !out || !fft || !win || !mag) return false;
    double sums[5]={}, squares[5]={};
    int np=0; float maxdb=-100.0f;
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
        reference_fft(fft);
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
        float *pw=power+t*B, *ml=mel+t*M;
        std::fill(ml,ml+M,0.0f);
        float mx=0;
        for(int k=0;k<B;k++){pw[k]=mag[k]*mag[k]; mx=std::max(mx,pw[k]);}
        for(auto w:mel_weights) ml[w.band]+=pw[w.bin]*w.w;
        for(int m=0;m<M;m++){ml[m]=10*log10f(std::max(1e-10f,ml[m])); maxdb=std::max(maxdb,ml[m]);}
        for(int k=14;k*DF<4000;k++) if(pw[k]>0.1f*mx && pw[k]>pw[k-1] && pw[k]>=pw[k+1]) {
            float a=pw[k-1], b=pw[k], c=pw[k+1], d=2*b-a-c;
            float shift=d>0?0.5f*(c-a)/d:0;
            peaks[np]=b+0.25f*(c-a)*shift; freqs[np++]=(k+shift)*DF;
        }
        vTaskDelay(2);
    }
    for(int k=0;k<5;k++) { double m=sums[k]/frames; out[52+2*k]=m; out[53+2*k]=sqrt(std::max(0.0,squares[k]/frames-m*m)); }
    // Orthonormal DCT-II over globally clipped log-mel energies.
    for(int k=0;k<20;k++) {
        float weights[M]; for(int m=0;m<M;m++) weights[m]=cosf(3.141592653589793f*k*(m+0.5f)/M)*sqrtf((k?2.0f:1.0f)/M);
        double sum=0, sq=0;
        for(int t=0;t<T;t++){float v=0; for(int m=0;m<M;m++) v+=weights[m]*std::max(mel[t*M+m],maxdb-80); sum+=v; sq+=(double)v*v;}
        double mean=sum/T; out[2*k]=mean; out[2*k+1]=sqrt(std::max(0.0,sq/T-mean*mean)); vTaskDelay(2);
    }
    // Librosa chroma tuning: median peak magnitude, 100-bin pitch residual histogram.
    float tuning=0;
    if(np){
        // Reuse mel workspace only after MFCC is finished; sort a separate copy of peaks.
        float *sorted=(float*)heap_caps_malloc(np*sizeof(float),MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
        if(!sorted) return false;
        std::copy(peaks,peaks+np,sorted); std::nth_element(sorted,sorted+np/2,sorted+np);
        float median=sorted[np/2]; if(np%2==0) median=(median+*std::max_element(sorted,sorted+np/2))*0.5f;
        heap_caps_free(sorted); int hist[100]={};
        for(int i=0;i<np;i++){if(peaks[i]>=median){float r=12*log2f(freqs[i]/27.5f); r-=floorf(r+0.5f); int b=std::max(0,std::min(99,(int)floorf((r+0.5f)*100))); hist[b]++;} if(i%256==0)vTaskDelay(2);}
        tuning=-0.5f+0.01f*(std::max_element(hist,hist+100)-hist);
    }
    float *ch=(float*)heap_caps_malloc(B*12*sizeof(float),MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
    if(!ch)return false;
    for(int k=0;k<B;k++){
        float q=12*log2f(std::max(1,k)*DF/27.5f)-tuning-(k==0?18:0);
        float width=k==0?18:std::max(1.0f,12*log2f((k+1.0f)/k)); float norm=0;
        for(int c=0;c<12;c++){float d=q-((c+3)%12); d-=12*floorf((d+6)/12); float v=expf(-2*d*d/(width*width)); ch[k*12+c]=v; norm+=v*v;}
        float oct=(q/12-5)/2; float scale=expf(-0.5f*oct*oct)/sqrtf(norm);
        for(int c=0;c<12;c++)ch[k*12+c]*=scale;
        if(k%16==0)vTaskDelay(2);
    }
    double cs[12]={};
    for(int t=0;t<T;t++){float v[12]={}; for(int k=0;k<B;k++)for(int c=0;c<12;c++)v[c]+=power[t*B+k]*ch[k*12+c]; float mx=*std::max_element(v,v+12); if(mx>0)for(int c=0;c<12;c++)cs[c]+=v[c]/mx; vTaskDelay(2);}
    heap_caps_free(ch); for(int c=0;c<12;c++)out[40+c]=cs[c]/T;
    return true;
}

int audio_cluster(const float *f) { int best=0; double bd=1e100; for(int c=0;c<4;c++){double d=0; for(int i=0;i<62;i++){double x=(f[i]-km_mean[i])/km_scale[i]-km_centers[c*62+i]; d+=x*x;} if(d<bd){bd=d;best=c;}} return best; }
