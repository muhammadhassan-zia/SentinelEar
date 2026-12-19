%% SentinelEar - Pre-Hardware DSP Validation (Synthetic 50 Hz Motor Model)
clear; clc; close all;
rng(42); % Fixed seed for reproducible results

fs = 16000;          % Matches ESP32 INMP441 sample rate (16 kHz)
T  = 5;              % 5-second clip
t  = (0:1/fs:T-1/fs)';

% 1. Normal 50 Hz rotating machine (fundamental + harmonics + mild noise)
normalAudio = 0.60*sin(2*pi*50*t) + 0.25*sin(2*pi*100*t) + ...
    0.10*sin(2*pi*150*t) + 0.15*randn(size(t));

% 2. Faulty machine (same motor + periodic bearing-wear impacts at ~12 Hz)
impulses = zeros(size(t));
impactTimes = 0.04 : (1/12) : T;
for k = 1:length(impactTimes)
    dt = t - impactTimes(k);
    mask = (dt >= 0) & (dt < 0.015);
    impulses(mask) = impulses(mask) + ...
        2.8 * exp(-350*dt(mask)) .* sin(2*pi*2400*dt(mask));
end
faultyAudio = normalAudio + impulses;

% Normalize and save both WAV files locally
normalAudio = normalAudio / max(abs(faultyAudio)) * 0.95;
faultyAudio = faultyAudio / max(abs(faultyAudio)) * 0.95;
audiowrite('normal_sample.wav', normalAudio, fs);
audiowrite('abnormal_sample.wav', faultyAudio, fs);

% 3. Extract features (same logic as SentinelEar firmware)
normalFeats = extractFeatures(normalAudio, fs);
faultyFeats = extractFeatures(faultyAudio, fs);

fprintf('Normal  -> RMS: %.4f  Crest: %.2f  Kurtosis: %.2f  PeakFreq: %.1f Hz\n', normalFeats);
fprintf('Faulty  -> RMS: %.4f  Crest: %.2f  Kurtosis: %.2f  PeakFreq: %.1f Hz\n', faultyFeats);

% Figure 1: Zoomed waveform comparison (first 0.5 seconds)
idxZoom = 1 : round(0.5*fs);
figure;
subplot(2,1,1); plot(t(idxZoom), normalAudio(idxZoom));
title('Normal 50 Hz Machine - Waveform (Simulated)'); xlabel('Time (s)'); ylabel('Amplitude'); grid on;
subplot(2,1,2); plot(t(idxZoom), faultyAudio(idxZoom));
title('Faulty Machine with Bearing Impacts - Waveform (Simulated)'); xlabel('Time (s)'); ylabel('Amplitude'); grid on;

% Figure 2: Feature comparison bar chart (auto-exported)
figBar = figure;
bar([normalFeats(2:3); faultyFeats(2:3)]');
set(gca, 'xticklabel', {'Crest Factor', 'Kurtosis'});
legend('Normal', 'Faulty', 'Location', 'northwest');
title('SentinelEar DSP Validation: Normal vs. Bearing Fault');
ylabel('Feature Value');
grid on;

exportgraphics(figBar, 'matlab_validation_plot.png', 'Resolution', 300);
disp('Done! Saved matlab_validation_plot.png');

function feats = extractFeatures(audio, fs)
audio = double(audio(:,1));
rmsVal = sqrt(mean(audio.^2));
crestFactor = max(abs(audio)) / rmsVal;
mu = mean(audio);
m2 = mean((audio - mu).^2);
m4 = mean((audio - mu).^4);
kurtosisVal = m4 / (m2^2);

N = length(audio);
Y = abs(fft(audio));
Y = Y(1:floor(N/2)+1);
freqAxis = (0:floor(N/2)) * (fs / N);
[~, idx] = max(Y);
peakFreq = freqAxis(idx);

feats = [rmsVal, crestFactor, kurtosisVal, peakFreq];
end