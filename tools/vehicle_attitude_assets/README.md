# Assets do indicador de atitude (roll/pitch)

Os dois mostradores usam as fotos fornecidas pelo usuário: `front_photo.jpg`
para roll e `side_photo.jpg` para pitch. O fundo branco é removido pelo
gerador; a linha laranja e o veículo formam uma imagem que gira no LVGL.
O fundo e a escala permanecem fixos. A bússola usa `top_photo.jpg`, com o
veículo fixo e a rosa dos ventos em uma camada independente. Ela permanece
parada e indica `sem sensor`; nenhum rumo é calculado ou simulado.

`attitude_background.png` contém o fundo e a escala derivados das camadas
`gauge_bg` e `gauge_lineart`, e `compass_background.png` contém apenas
`gauge_bg`, do projeto
[upiir/pitch_roll_indicator](https://github.com/upiir/pitch_roll_indicator),
redimensionados para 220×220 pixels. Copyright (c) 2024 upir, licença MIT:
veja [LICENSE-upiir.txt](./LICENSE-upiir.txt). As fotos do veículo não fazem
parte do projeto original.

As marcações são simétricas nos dois sentidos:

| Indicador | Branco | Laranja | Vermelho |
|---|---|---|---|
| Roll | abaixo de 25° | de 25° até 30° | acima de 30° |
| Pitch | abaixo de 30° | de 30° até 35° | acima de 35° |

Essas faixas seguem a tabela fornecida pelo usuário; para roll, usa-se 25°
como início conservador da faixa laranja indicada como 25°–28°. São apenas
referências visuais, **não** limites seguros comprovados ou especificações
confirmadas da GM. A estabilidade depende, entre outros fatores, da carga,
do terreno e da dinâmica do veículo.

O giro visual é limitado a ±45°, mas o número mostra a medição calibrada sem
limitar. A cor do número acompanha os mesmos limiares. A frequência de envio
do status do relé permanece em aproximadamente uma vez por segundo.
Se o sensor estiver indisponível ou o enlace cair, os mostradores indicam
`sem sensor` ou `sem link`, em vez de apresentar o último valor como atual.

## Regenerar

Com Pillow instalado, execute nesta pasta:

```powershell
& "$env:USERPROFILE\.platformio\penv\Scripts\python.exe" build_assets.py
```

O comando sobrescreve `src/lcd_main/vehicle_attitude_assets.c` e `.h`.
As imagens intermediárias ficam em `out/`. Compile o ambiente `lcd_display`
após regenerar. O formato gerado exige `LV_COLOR_DEPTH=16` e
`LV_COLOR_16_SWAP=0`. Os limites no início do gerador também são exportados
para o firmware, mantendo a cor do valor e a da escala consistentes.

Para trocar as fotos, forneça imagens com fundo branco contínuo e ajuste
`FRONT_W`, `SIDE_W` ou `TOP_W` se necessário. Confira os recortes em `out/`;
objetos brancos conectados ao fundo podem exigir edição manual.
