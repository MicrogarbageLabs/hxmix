/* ============================================================
 *  hxm_out_wasapi.c -- Windows output through WASAPI, shared mode,
 *  event-driven: the device's period event paces a thread that renders
 *  exactly the frames the device has room for.
 *
 *  Adapted from SNES_HX421 runtime/hx421_wasapi.c (itself from
 *  microgarbage's audio_sink_wasapi.c). The lesson kept from there: open
 *  at the device's own mix rate (hxm_out_native_rate) rather than leaning
 *  on AUTOCONVERTPCM's resampler, so the mixer, not Windows, sets the
 *  rate. AUTOCONVERTPCM is still asked for, in case they differ.
 *
 *  Link: ole32 (MinGW: -lole32). C, COBJMACROS.
 *
 *  Public domain (CC0). No warranty.
 * ============================================================ */
#if defined(_WIN32)

#define INITGUID
#define COBJMACROS
#include "hxmix_out.h"

#include <windows.h>
#include <objbase.h>
#include <mmdeviceapi.h>
#include <audioclient.h>
#include <stdlib.h>
#include <string.h>

#ifndef AUDCLNT_STREAMFLAGS_AUTOCONVERTPCM
#define AUDCLNT_STREAMFLAGS_AUTOCONVERTPCM 0x80000000
#endif
#ifndef AUDCLNT_STREAMFLAGS_SRC_DEFAULT_QUALITY
#define AUDCLNT_STREAMFLAGS_SRC_DEFAULT_QUALITY 0x08000000
#endif

struct hxm_out {
    hxmix              *m;
    IAudioClient       *client;
    IAudioRenderClient *render;
    HANDLE              evt, th;
    UINT32              frames;     /* device buffer */
    volatile LONG       run;
    volatile LONG       xruns;
    volatile LONG       delay;      /* frames queued, plus the engine's latency */
    UINT32              engine;     /* the engine's latency, frames */
    int                 com;
};

static IAudioClient *default_client(void) {
    IMMDeviceEnumerator *en = NULL;
    IMMDevice *dev = NULL;
    IAudioClient *cl = NULL;
    if (FAILED(CoCreateInstance(&CLSID_MMDeviceEnumerator, NULL, CLSCTX_ALL,
                                &IID_IMMDeviceEnumerator, (void **)&en))) return NULL;
    if (SUCCEEDED(IMMDeviceEnumerator_GetDefaultAudioEndpoint(en, eRender, eConsole, &dev))) {
        IMMDevice_Activate(dev, &IID_IAudioClient, CLSCTX_ALL, NULL, (void **)&cl);
        IMMDevice_Release(dev);
    }
    IMMDeviceEnumerator_Release(en);
    return cl;
}

uint32_t hxm_out_native_rate(void) {
    uint32_t rate = 48000;
    int com = SUCCEEDED(CoInitializeEx(NULL, COINIT_MULTITHREADED));
    IAudioClient *cl = default_client();
    if (cl) {
        WAVEFORMATEX *mix = NULL;
        if (SUCCEEDED(IAudioClient_GetMixFormat(cl, &mix)) && mix) {
            rate = (uint32_t)mix->nSamplesPerSec;
            CoTaskMemFree(mix);
        }
        IAudioClient_Release(cl);
    }
    if (com) CoUninitialize();
    return rate;
}

static DWORD WINAPI worker(LPVOID arg) {
    hxm_out *o = arg;
    SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL);
    while (InterlockedCompareExchange(&o->run, 0, 0)) {
        if (WaitForSingleObject(o->evt, 200) != WAIT_OBJECT_0) continue;
        UINT32 pad = 0;
        if (FAILED(IAudioClient_GetCurrentPadding(o->client, &pad))) break;
        if (pad == 0) InterlockedIncrement(&o->xruns);     /* it ran dry */
        UINT32 n = o->frames - pad;
        if (!n) continue;
        BYTE *data = NULL;
        if (FAILED(IAudioRenderClient_GetBuffer(o->render, n, &data)) || !data) break;
        hxm_render(o->m, (int16_t *)data, n);
        IAudioRenderClient_ReleaseBuffer(o->render, n, 0);
        InterlockedExchange(&o->delay, (LONG)(pad + n + o->engine));
    }
    return 0;
}

hxm_out *hxm_out_start(hxmix *m, uint32_t period) {
    if (!m) return NULL;
    hxm_out *o = calloc(1, sizeof *o);
    if (!o) return NULL;
    o->m = m;
    o->com = SUCCEEDED(CoInitializeEx(NULL, COINIT_MULTITHREADED));
    o->client = default_client();
    if (!o->client) goto fail;

    WAVEFORMATEX wf;
    memset(&wf, 0, sizeof wf);
    wf.wFormatTag = WAVE_FORMAT_PCM;
    wf.nChannels = 2;
    wf.nSamplesPerSec = hxm_rate(m);
    wf.wBitsPerSample = 16;
    wf.nBlockAlign = 4;
    wf.nAvgBytesPerSec = wf.nSamplesPerSec * 4;
    /* the device buffer: four periods, at least 40 ms (100 ns units) */
    if (!period) period = hxm_rate(m) / 100;
    REFERENCE_TIME dur = (REFERENCE_TIME)period * 4 * 10000000 / hxm_rate(m);
    if (dur < 400000) dur = 400000;
    if (FAILED(IAudioClient_Initialize(o->client, AUDCLNT_SHAREMODE_SHARED,
                                       AUDCLNT_STREAMFLAGS_EVENTCALLBACK |
                                       AUDCLNT_STREAMFLAGS_AUTOCONVERTPCM |
                                       AUDCLNT_STREAMFLAGS_SRC_DEFAULT_QUALITY,
                                       dur, 0, &wf, NULL))) goto fail;
    if (!(o->evt = CreateEvent(NULL, FALSE, FALSE, NULL))) goto fail;
    if (FAILED(IAudioClient_SetEventHandle(o->client, o->evt))) goto fail;
    if (FAILED(IAudioClient_GetBufferSize(o->client, &o->frames))) goto fail;
    if (FAILED(IAudioClient_GetService(o->client, &IID_IAudioRenderClient, (void **)&o->render))) goto fail;
    {   /* start on silence so the first period has something to play */
        BYTE *data = NULL;
        if (SUCCEEDED(IAudioRenderClient_GetBuffer(o->render, o->frames, &data)) && data)
            IAudioRenderClient_ReleaseBuffer(o->render, o->frames, AUDCLNT_BUFFERFLAGS_SILENT);
    }
    {
        REFERENCE_TIME lat = 0;
        if (SUCCEEDED(IAudioClient_GetStreamLatency(o->client, &lat)))
            o->engine = (UINT32)((uint64_t)lat * hxm_rate(m) / 10000000);
    }
    if (FAILED(IAudioClient_Start(o->client))) goto fail;
    o->run = 1;
    if (!(o->th = CreateThread(NULL, 0, worker, o, 0, NULL))) { IAudioClient_Stop(o->client); goto fail; }
    return o;
fail:
    if (o->render) IAudioRenderClient_Release(o->render);
    if (o->client) IAudioClient_Release(o->client);
    if (o->evt) CloseHandle(o->evt);
    if (o->com) CoUninitialize();
    free(o);
    return NULL;
}

void hxm_out_stop(hxm_out *o) {
    if (!o) return;
    InterlockedExchange(&o->run, 0);
    SetEvent(o->evt);
    WaitForSingleObject(o->th, INFINITE);
    CloseHandle(o->th);
    IAudioClient_Stop(o->client);
    IAudioRenderClient_Release(o->render);
    IAudioClient_Release(o->client);
    CloseHandle(o->evt);
    if (o->com) CoUninitialize();
    free(o);
}

uint32_t hxm_out_xruns(const hxm_out *o) { return o ? (uint32_t)o->xruns : 0; }
uint32_t hxm_out_delay(const hxm_out *o) { return o ? (uint32_t)o->delay : 0; }

#endif /* _WIN32 */
