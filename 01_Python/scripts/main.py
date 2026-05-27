# Import de bibliotecas
import numpy as np
import matplotlib.pyplot as plt
import serial
import time

# Clase del filtro
class RaisedCosineFilter:
  def __init__(self, alpha=0.25, span=6, sps=8, rrc=True):
    """
    Filtro de coseno realzado o raíz de coseno realzado.
    
    Parámetros:
    - alpha: Factor de roll-off (0 <= alpha <= 1)
    - span: Duración total del filtro en símbolos
    - sps: Muestras por símbolo
    - rrc: Si True, genera raíz de coseno realzado; si False, coseno realzado
    """
    self.alpha = alpha
    self.span = span
    self.sps = sps
    self.rrc = rrc
    self.taps = self._generate_filter()

  def _generate_filter(self):
    T = 1  # Duración del símbolo (normalizado)
    N = self.span * self.sps
    t = np.arange(-N//2, N//2 + 1) / self.sps
    if self.rrc:
      # Filtro Root Raised Cosine
      h = np.zeros_like(t)
      for i in range(len(t)):
        ti = t[i]
        if ti == 0.0:
          h[i] = 1.0 - self.alpha + (4 * self.alpha / np.pi)
        elif abs(ti) == T / (4 * self.alpha):
          h[i] = (self.alpha / np.sqrt(2)) * (
              ((1 + 2/np.pi) * (np.sin(np.pi/(4*self.alpha)))) +
              ((1 - 2/np.pi) * (np.cos(np.pi/(4*self.alpha))))
          )
        else:
          h[i] = (np.sin(np.pi * ti * (1 - self.alpha) / T) +
                  4 * self.alpha * ti / T *
                  np.cos(np.pi * ti * (1 + self.alpha) / T)) / \
                 (np.pi * ti * (1 - (4 * self.alpha * ti / T) ** 2))
    else:
        # Filtro Raised Cosine clásico
        h = np.zeros_like(t)
        for i in range(len(t)):
          ti = t[i]
          if ti == 0.0:
            h[i] = 1.0
          elif abs(ti) == T / (2 * self.alpha):
            h[i] = (np.pi / 4) * np.sinc(1 / (2 * self.alpha))
          else:
            h[i] = np.sinc(ti / T) * \
                   np.cos(np.pi * self.alpha * ti / T) / \
                   (1 - (2 * self.alpha * ti / T) ** 2)
    return h

  def plot(self, time_domain=True, freq_domain=False):
    t = np.arange(-len(self.taps)//2, len(self.taps)//2 + 1) / self.sps
    if time_domain:
      plt.figure(figsize=(10, 4))
      plt.plot(t[:len(self.taps)], self.taps, label="Impulse Response")
      plt.title("Raised Cosine Filter (Time Domain)")
      plt.xlabel("Time [symbol periods]")
      plt.ylabel("Amplitude")
      plt.grid(True)
      plt.legend()
      plt.tight_layout()
      plt.show()

    if freq_domain:
      H = np.fft.fftshift(np.fft.fft(self.taps, 1024))
      f = np.linspace(-0.5, 0.5, len(H), endpoint=False)
      plt.figure(figsize=(10, 4))
      plt.plot(f, 20 * np.log10(np.abs(H) + 1e-6), label="Frequency Response [dB]")
      plt.title("Raised Cosine Filter (Frequency Domain)")
      plt.xlabel("Normalized Frequency [×π rad/sample]")
      plt.ylabel("Magnitude [dB]")
      plt.grid(True)
      plt.legend()
      plt.tight_layout()
      plt.show()

  def get_coefficients(self):
    return self.taps

# Handler de comandos
def handler(cmd, filtros):
  if cmd.startswith("filtro"):
    try:
      args = cmd[cmd.index("(")+1:cmd.index(")")].split(",")
      alpha, span, sps = float(args[0]), int(args[1]), int(args[2])
      rrc = args[3].strip() != "false" if len(args) > 3 else True
      filtros.append(RaisedCosineFilter(alpha, span, sps, rrc))
      return(f"Filtro creado: alpha={alpha}, span={span}, sps={sps}, rrc={rrc}")
    except Exception as e: print(f"Error: {e}")

  if cmd == "plot":
    if not filtros: return "Sin filtros"
    fig, ejes = plt.subplots(2, 1, figsize=(10, 8))
    for f in filtros:
      t = np.arange(len(f.taps)) / f.sps - f.span / 2
      etiqueta = f"α={f.alpha} span={f.span} sps={f.sps} {'RRC' if f.rrc else 'RC'}"
      H = np.fft.fftshift(np.fft.fft(f.taps, 1024))
      freq = np.linspace(-0.5, 0.5, 1024, endpoint=False)
      ejes[0].plot(freq, 20 * np.log10(np.abs(H) + 1e-6), label=etiqueta)
      ejes[1].plot(freq, np.angle(H), label=etiqueta)
    for eje, titulo, ylabel in zip(
      ejes,
      ["Módulo", "Fase"],
      ["Magnitud [dB]", "Fase [rad]"]
    ):
      eje.set(title=titulo, xlabel="Frecuencia Normalizada", ylabel=ylabel)
      eje.grid(True); eje.legend(loc="upper right")
    plt.tight_layout(); plt.show()
    return f"{len(filtros)} filtro(s) dibujados"

# Creación del "Puerto serie"
puerto = serial.serial_for_url('loop://', timeout=1)


# Init
puerto.isOpen()
puerto.timeout=None
puerto.flushInput()
puerto.flushOutput()

filtros = []

greeter = [79*"-",
           "Procom 2026",
           "Ingrese chau para finalizar el programa",
           "Ingrese filtro(alfa, span, sps, rrc) para crear un filtro",
           "Ingrese plot para dibujar los filtros\n"]
for line in greeter: print(line)

# "App" de interacción
while puerto.isOpen():
  tx = input("> ").casefold()
  if tx == "chau": 
      puerto.close()
      print(79*"-")
  else:
    # mando el comando por tx
    tx_v = []
    for char in tx: tx_v.append(char)
    for char in tx_v: puerto.write(char.encode())
    # recibo el comando en rx
    rx = ""
    while puerto.inWaiting() > 0: rx += puerto.read(1).decode()
    if rx != "" and (r := handler(rx, filtros)): print("< " + r)
