# Mapeamento Local com Grade de Ocupação e Sensor Laser

Implementação, em MATLAB, de uma simulação de mapeamento local que atualiza uma grade probabilística de ocupação usando leituras de laser enquanto um veículo percorre um cenário.

## Objetivo

Implementar o modelo inverso do sensor e atualizar a grade em log-odds para distinguir espaço livre, regiões ocupadas e áreas ainda não observadas.

## Como executar

Abra esta pasta no MATLAB e execute:

```matlab
main_clean
```

O script usa o modelo cinemático, o laser ligado e a câmera desligada por padrão. Os mapas e as imagens de pista necessários ao cenário estão nesta pasta.

## Arquivos

- `main_clean.m`: configura e executa a simulação.
- `inverse_sensor_modelM.m` e `Occ_Grid.m`: modelo inverso do sensor e grade de ocupação.
- Arquivos `.m`: classes e funções do robô, mapa, laser e visualização.
- Arquivos `.png`: mapas, cenários e resultados gráficos.
- `Relatório – Aula Prática 5 Grade de Ocupação.docx`: implementação, parâmetros e discussão.

## Resultado resumido

A simulação atualiza a ocupação estimada à medida que o veículo percorre o cenário e recebe leituras do laser. A visualização da grade separa regiões livres, ocupadas e não observadas.

## Dependências

Alguns utilitários de transformações geométricas e de acesso a imagens foram excluídos da publicação por conterem avisos explícitos de copyright. Instale as dependências apropriadas e respeite os termos dos respectivos titulares. O binário MATLAB compilado para Windows também não foi incluído.

Não foi definida uma licença de redistribuição para este repositório.# Mapeamento Local com Grade de Ocupação e Sensor Laser

Atividade MATLAB de mapeamento local: atualizar uma grade probabilística de ocupação usando leituras de laser enquanto um veículo percorre um cenário simulado.

## Objetivo

Implementar o modelo inverso do sensor e a atualização da grade em log-odds. A visualização distingue espaço livre, regiões ocupadas e áreas ainda não observadas.

## Como executar

Abra esta pasta no MATLAB e execute:

```matlab
main_clean
```

O script usa o modelo cinemático, laser ligado e câmera desligada por padrão. Os mapas e imagens de pista necessários ao cenário estão nesta pasta.

## Arquivos

- `main_clean.m`: configura e executa a simulação.
- `inverse_sensor_modelM.m` e `Occ_Grid.m`: modelo inverso do sensor e grade de ocupação.
- Classes e funções `.m`: robô, mapa, laser e visualização.
- Imagens `.png`: mapas e cenários usados pelo simulador.
- `Relatório – Aula Prática 5 Grade de Ocupação.docx`: implementação, parâmetros e discussão.

## Dependências e redistribuição

Alguns utilitários de transformações geométricas e de acesso a imagens foram excluídos da publicação por conterem avisos explícitos de copyright. Para executar os caminhos que os utilizam, instale as dependências apropriadas e respeite os termos dos respectivos titulares. O binário MATLAB compilado para Windows também não foi incluído.

Não foi definida uma licença de redistribuição para este repositório.
