# Занятие 12 (24 ноября). Символьная синхронизация. Прототипирование частотной синхронизации

## Практика

Продолжили доработку символьной синхронизации и интерфейса ImGui: добавили управление параметрами модуляции (`BPSK`/`QPSK`, `SPS`, амплитуда, пауза), настройку масштаба и ручной доворот фазы созвездия, а также оформили `README.md`.

Кроме того, был реализован прототип алгоритма петли Костаса (Costas Loop) 2-го порядка на Python для частотной и фазовой синхронизации. Также стало понятно, что нужно пересмотреть порядок алгоритмов на приёмнике. Текущий порядок:

`свёртка → частотная синхронизация → символьная синхронизация`

```python
N = len(samples)
phase = 0
freq = 0
# These next two params is what to adjust, to make the feedback loop faster or slower (which impacts stability)
alpha = 0.132
beta = 0.00932
out = np.zeros(N, dtype=np.complex64)
freq_log = []
for i in range(N):
    out[i] = samples[i] * np.exp(-1j*phase) # adjust the input sample by the inverse of the estimated phase offset
    error = np.real(out[i]) * np.imag(out[i]) # This is the error formula for 2nd order Costas Loop (e.g. for BPSK)

    # Advance the loop (recalc phase and freq offset)
    freq += (beta * error)
    freq_log.append(freq * fs / (2*np.pi)) # convert from angular velocity to Hz for logging
    phase += freq + (alpha * error)

    # Optional: Adjust phase so its always between 0 and 2pi, recall that phase wraps around every 2pi
    while phase >= 2*np.pi:
        phase -= 2*np.pi
    while phase < 0:
        phase += 2*np.pi

# Plot freq over time to see how long it takes to hit the right offset
plt.plot(freq_log,'.-')
plt.show()
```

![image.png](images/lesson_12.png)
