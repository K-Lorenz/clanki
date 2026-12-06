// Mittelwert je Ausgabesample, mit durchlaufender Phase auch bei 44,1 kHz.
class ClankiMicrophone extends AudioWorkletProcessor {
  constructor() {
    super();
    this.ratio = sampleRate / 16000;
    this.left = this.ratio;
    this.sum = 0;
    this.chunk = new Int16Array(1600);
    this.index = 0;
  }
  process(inputs) {
    const input = inputs[0]?.[0];
    if (!input) return true;
    for (const sample of input) {
      let weight = 1;
      while (weight > 1e-8) {
        const take = Math.min(weight, this.left);
        this.sum += sample * take;
        this.left -= take;
        weight -= take;
        if (this.left < 1e-8) {
          const value = Math.max(-1, Math.min(1, this.sum / this.ratio));
          this.chunk[this.index++] = Math.round(value * (value < 0 ? 32768 : 32767));
          this.left = this.ratio;
          this.sum = 0;
          if (this.index === this.chunk.length) {
            this.port.postMessage(this.chunk.buffer, [this.chunk.buffer]);
            this.chunk = new Int16Array(1600);
            this.index = 0;
          }
        }
      }
    }
    return true;
  }
}
registerProcessor('clanki-microphone', ClankiMicrophone);
