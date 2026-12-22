# Занятие 3 (22 сентября). Знакомство с библиотеками SoapySDR, libiio для работы с Adalm Pluto SDR

## Лекция: Введение в архитектуру SDR-устройств

Рассмотрели архитектуру SDR-устройств с прямым преобразованием (Zero-IF): квадратурный модулятор и демодулятор, перенос спектра в основную полосу частот и обратно, работу буферов ввода-вывода при потоковом обмене IQ-отсчётами между хостом и SDR.

## Практика

Были установлены необходимые библиотеки для работы с ADALM-Pluto из кода на C/C++:

**SoapySDR**

```bash
sudo apt-get install python3-pip python3-setuptools
sudo apt-get install cmake g++ libpython3-dev python3-numpy swig python3-matplotlib

git clone --branch soapy-sdr-0.8.1 https://github.com/TelecomDep/SoapySDR.git

cd SoapySDR
mkdir build && cd build

cmake ../

make -j`nproc` # nproc - количество потоков, например make -j16
sudo make install
sudo ldconfig
```

**Libiio**

```bash
sudo apt-get install libxml2 libxml2-dev bison flex libcdk5-dev cmake
sudo apt-get install libusb-1.0-0-dev libaio-dev pkg-config
sudo apt install libavahi-common-dev libavahi-client-dev

git clone --branch v0.24 https://github.com/TelecomDep/libiio.git

cd libiio
mkdir build && cd build
cmake ../
make -j`nproc` # nproc - количество потоков, например make -j16
sudo make install
```

**LibAD9361**

```bash
git clone --branch v0.3 https://github.com/TelecomDep/libad9361-iio.git
cd libad9361-iio

mkdir build && cd build

cmake ../

make -j`nproc` # nproc - количество потоков, например make -j16
sudo make install
sudo ldconfig
```

**SoapyPlutoSDR**

```bash
git clone --branch sdr_gadget_timestamping https://github.com/TelecomDep/SoapyPlutoSDR.git
cd SoapyPlutoSDR

mkdir build && cd build

cmake ../

make -j`nproc` # nproc - количество потоков, например make -j16
sudo make install
sudo ldconfig
```

Был проанализирован и запущен пример инициализации SDR-устройства и работы с потоками `rxStream` / `txStream` (`SoapySDRDevice_make`, `setupStream`, `readStream`, `writeStream`), создан `CMakeLists.txt`. Передача отсчётов прошла успешно.

В качестве дополнительного задания нужно было передать синусоиду. Выполнено это задание было за счёт изменения цикла наполнения буфера:

```c
double tone_freq = 10e3;
double amplitude = 20000.0;
for (size_t i = 0; i < tx_mtu; i++)
{
    double t = (double)i / sample_rate;
    tx_buff[2 * i]     = (int16_t)(amplitude * cos(2.0 * M_PI * tone_freq * t));
    tx_buff[2 * i + 1] = (int16_t)(amplitude * sin(2.0 * M_PI * tone_freq * t));
}
```

Передача прошла успешно.

Принятый сигнал:

![GNU_signal.png](images/GNU_signal.png)
