#include <iostream>
#include <vector>
#include <queue>
#include <stack>
#include <cmath>
#include <chrono>
#include <algorithm>
#include <random>
#include <iomanip>

using namespace std;
using namespace std::chrono;

// Constantes para os terrenos
const int GRAMA = 1;
const int LAMA = 5;
const int PAREDE = -1;

// Estrutura para representar coordenadas
struct Ponto {
    int x, y;
    bool operator==(const Ponto& o) const { return x == o.x && y == o.y; }
    bool operator!=(const Ponto& o) const { return !(*this == o); }
};

// Estrutura do Nó para as árvores de busca
struct No {
    Ponto pt;
    int g, h;
    No* pai;
    
    No(Ponto p, int _g, int _h, No* _pai) : pt(p), g(_g), h(_h), pai(_pai) {}
    int f() const { return g + h; }
};

// Comparadores para as Filas de Prioridade
struct ComparaGulosa {
    bool operator()(No* a, No* b) { return a->h > b->h; }
};

struct ComparaAStar {
    bool operator()(No* a, No* b) { return a->f() > b->f(); }
};

class Labirinto {
private:
    int n;
    vector<vector<int>> mapa;
    Ponto origem, destino;
    int nosExpandidos;

    // Movimentos possíveis: Cima, Baixo, Esquerda, Direita
    int dx[4] = {-1, 1, 0, 0};
    int dy[4] = {0, 0, -1, 1};

    bool ehValido(int x, int y) {
        return (x >= 0 && x < n && y >= 0 && y < n && mapa[x][y] != PAREDE);
    }

    int heuristica(Ponto a, Ponto b) {
        return abs(a.x - b.x) + abs(a.y - b.y); // Distância Manhattan
    }

    void imprimirResultado(string nomeAlgoritmo, No* noDestino, double tempoMs) {
        cout << "\n=== Resultados: " << nomeAlgoritmo << " ===\n";
        if (!noDestino) {
            cout << "Caminho nao encontrado!\n";
            return;
        }

        vector<Ponto> caminho;
        No* atual = noDestino;
        while (atual != nullptr) {
            caminho.push_back(atual->pt);
            atual = atual->pai;
        }
        reverse(caminho.begin(), caminho.end());

        cout << "Tempo de Execucao: " << tempoMs << " ms\n";
        cout << "Nos Expandidos: " << nosExpandidos << "\n";
        cout << "Custo Total do Caminho: " << noDestino->g << "\n";
        cout << "Caminho (Coordenadas): ";
        for (const auto& p : caminho) {
            cout << "(" << p.x << "," << p.y << ") ";
        }
        cout << "\n\nMelhor caminho no mapa (O = Origem, D = Destino, * = Caminho):\n";
        
        vector<vector<char>> mapaVisual(n, vector<char>(n, '.'));
        for (int i = 0; i < n; i++) {
            for (int j = 0; j < n; j++) {
                if (mapa[i][j] == PAREDE) mapaVisual[i][j] = '#';
                else if (mapa[i][j] == LAMA) mapaVisual[i][j] = '~';
                else mapaVisual[i][j] = '.'; // Grama
            }
        }
        for (const auto& p : caminho) mapaVisual[p.x][p.y] = '*';
        mapaVisual[origem.x][origem.y] = 'O';
        mapaVisual[destino.x][destino.y] = 'X';

        for (int i = 0; i < n; i++) {
            for (int j = 0; j < n; j++) {
                cout << mapaVisual[i][j] << " ";
            }
            cout << "\n";
        }
    }

public:
    Labirinto(int tamanho, int qtdParedes) : n(tamanho) {
        mapa.assign(n, vector<int>(n, GRAMA));
        random_device rd;
        mt19937 gen(rd());
        uniform_int_distribution<> disTipo(1, 10);
        uniform_int_distribution<> disPos(0, n - 1);

        // Preencher com grama (custo 1) e lama (custo 5)
        for (int i = 0; i < n; i++) {
            for (int j = 0; j < n; j++) {
                mapa[i][j] = (disTipo(gen) > 7) ? LAMA : GRAMA;
            }
        }

        // Posicionar Paredes
        int paredesColocadas = 0;
        while (paredesColocadas < qtdParedes) {
            int x = disPos(gen);
            int y = disPos(gen);
            if (mapa[x][y] != PAREDE) {
                mapa[x][y] = PAREDE;
                paredesColocadas++;
            }
        }

        // Definir Origem e Destino
        do { origem = {disPos(gen), disPos(gen)}; } while (mapa[origem.x][origem.y] == PAREDE);
        do { destino = {disPos(gen), disPos(gen)}; } while (mapa[destino.x][destino.y] == PAREDE || origem == destino);
    }

    void imprimirLabirintoInicial() {
        cout << "\n--- Labirinto Inicial ---\n";
        cout << "Legenda: . (Grama: Custo 1) | ~ (Lama: Custo 5) | # (Parede) | O (Origem) | X (Destino)\n";
        for (int i = 0; i < n; i++) {
            for (int j = 0; j < n; j++) {
                if (i == origem.x && j == origem.y) cout << "O ";
                else if (i == destino.x && j == destino.y) cout << "X ";
                else if (mapa[i][j] == PAREDE) cout << "# ";
                else if (mapa[i][j] == LAMA) cout << "~ ";
                else cout << ". ";
            }
            cout << "\n";
        }
        cout << "Origem: (" << origem.x << "," << origem.y << ") -> Destino: (" << destino.x << "," << destino.y << ")\n";
    }

    // 1. Busca em Largura (BFS)
    void buscaLargura() {
        nosExpandidos = 0;
        auto inicioTime = high_resolution_clock::now();
        
        queue<No*> fronteira;
        vector<vector<bool>> visitado(n, vector<bool>(n, false));
        vector<No*> lixo; // Para gerenciar memoria

        No* inicial = new No(origem, 0, 0, nullptr);
        fronteira.push(inicial);
        visitado[origem.x][origem.y] = true;
        lixo.push_back(inicial);

        No* alvoEncontrado = nullptr;

        while (!fronteira.empty()) {
            No* atual = fronteira.front();
            fronteira.pop();
            nosExpandidos++;

            if (atual->pt == destino) {
                alvoEncontrado = atual;
                break;
            }

            for (int i = 0; i < 4; i++) {
                int nx = atual->pt.x + dx[i];
                int ny = atual->pt.y + dy[i];

                if (ehValido(nx, ny) && !visitado[nx][ny]) {
                    visitado[nx][ny] = true;
                    int novoCusto = atual->g + mapa[nx][ny];
                    No* vizinho = new No({nx, ny}, novoCusto, 0, atual);
                    fronteira.push(vizinho);
                    lixo.push_back(vizinho);
                }
            }
        }

        auto fimTime = high_resolution_clock::now();
        imprimirResultado("Busca em Largura (BFS)", alvoEncontrado, duration<double, milli>(fimTime - inicioTime).count());
        for (No* n : lixo) delete n;
    }

    // 2. Busca em Profundidade (DFS)
    void buscaProfundidade() {
        nosExpandidos = 0;
        auto inicioTime = high_resolution_clock::now();
        
        stack<No*> fronteira;
        vector<vector<bool>> visitado(n, vector<bool>(n, false));
        vector<No*> lixo;

        No* inicial = new No(origem, 0, 0, nullptr);
        fronteira.push(inicial);
        lixo.push_back(inicial);

        No* alvoEncontrado = nullptr;

        while (!fronteira.empty()) {
            No* atual = fronteira.top();
            fronteira.pop();
            
            if (visitado[atual->pt.x][atual->pt.y]) continue;
            visitado[atual->pt.x][atual->pt.y] = true;
            nosExpandidos++;

            if (atual->pt == destino) {
                alvoEncontrado = atual;
                break;
            }

            for (int i = 0; i < 4; i++) {
                int nx = atual->pt.x + dx[i];
                int ny = atual->pt.y + dy[i];

                if (ehValido(nx, ny) && !visitado[nx][ny]) {
                    int novoCusto = atual->g + mapa[nx][ny];
                    No* vizinho = new No({nx, ny}, novoCusto, 0, atual);
                    fronteira.push(vizinho);
                    lixo.push_back(vizinho);
                }
            }
        }

        auto fimTime = high_resolution_clock::now();
        imprimirResultado("Busca em Profundidade (DFS)", alvoEncontrado, duration<double, milli>(fimTime - inicioTime).count());
        for (No* n : lixo) delete n;
    }

    // 3. Busca Gulosa
    void buscaGulosa() {
        nosExpandidos = 0;
        auto inicioTime = high_resolution_clock::now();
        
        priority_queue<No*, vector<No*>, ComparaGulosa> fronteira;
        vector<vector<bool>> visitado(n, vector<bool>(n, false));
        vector<No*> lixo;

        No* inicial = new No(origem, 0, heuristica(origem, destino), nullptr);
        fronteira.push(inicial);
        visitado[origem.x][origem.y] = true;
        lixo.push_back(inicial);

        No* alvoEncontrado = nullptr;

        while (!fronteira.empty()) {
            No* atual = fronteira.top();
            fronteira.pop();
            nosExpandidos++;

            if (atual->pt == destino) {
                alvoEncontrado = atual;
                break;
            }

            for (int i = 0; i < 4; i++) {
                int nx = atual->pt.x + dx[i];
                int ny = atual->pt.y + dy[i];

                if (ehValido(nx, ny) && !visitado[nx][ny]) {
                    visitado[nx][ny] = true;
                    int novoCusto = atual->g + mapa[nx][ny];
                    No* vizinho = new No({nx, ny}, novoCusto, heuristica({nx, ny}, destino), atual);
                    fronteira.push(vizinho);
                    lixo.push_back(vizinho);
                }
            }
        }

        auto fimTime = high_resolution_clock::now();
        imprimirResultado("Busca Gulosa", alvoEncontrado, duration<double, milli>(fimTime - inicioTime).count());
        for (No* n : lixo) delete n;
    }

    // 4. Busca A*
    void buscaAStar() {
        nosExpandidos = 0;
        auto inicioTime = high_resolution_clock::now();
        
        priority_queue<No*, vector<No*>, ComparaAStar> fronteira;
        vector<vector<int>> custoG(n, vector<int>(n, 1e9)); // Rastrear o melhor G
        vector<No*> lixo;

        No* inicial = new No(origem, 0, heuristica(origem, destino), nullptr);
        fronteira.push(inicial);
        custoG[origem.x][origem.y] = 0;
        lixo.push_back(inicial);

        No* alvoEncontrado = nullptr;

        while (!fronteira.empty()) {
            No* atual = fronteira.top();
            fronteira.pop();
            
            if (atual->g > custoG[atual->pt.x][atual->pt.y]) continue;
            nosExpandidos++;

            if (atual->pt == destino) {
                alvoEncontrado = atual;
                break;
            }

            for (int i = 0; i < 4; i++) {
                int nx = atual->pt.x + dx[i];
                int ny = atual->pt.y + dy[i];

                if (ehValido(nx, ny)) {
                    int novoCusto = atual->g + mapa[nx][ny];
                    
                    if (novoCusto < custoG[nx][ny]) {
                        custoG[nx][ny] = novoCusto;
                        No* vizinho = new No({nx, ny}, novoCusto, heuristica({nx, ny}, destino), atual);
                        fronteira.push(vizinho);
                        lixo.push_back(vizinho);
                    }
                }
            }
        }

        auto fimTime = high_resolution_clock::now();
        imprimirResultado("Busca A*", alvoEncontrado, duration<double, milli>(fimTime - inicioTime).count());
        for (No* n : lixo) delete n;
    }
};

int main() {
    cout << "=== Sistema de Resolucao de Labirintos ===\n";
    
    int n, paredes;
    cout << "Digite o tamanho do labirinto (n): ";
    cin >> n;
    
    cout << "Digite a quantidade de paredes: ";
    cin >> paredes;

    // Garante que o número de paredes não exceda o limite lógico (espaço para origem e destino)
    if (paredes >= n * n - 2) paredes = n * n - 3;

    Labirinto lab(n, paredes);
    
    // Exibe os dados que para o relatório
    lab.imprimirLabirintoInicial(); // 
    
    // Executa e imprime os dados de cada algoritmo
    lab.buscaLargura();
    lab.buscaProfundidade();
    lab.buscaGulosa();
    lab.buscaAStar();

    return 0;
}