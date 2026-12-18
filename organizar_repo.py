#!/usr/bin/env python3
import argparse
from pathlib import Path

# "pasta": [subpastas]  ->  lista vazia = pasta sem subpastas
ESTRUTURA = {
    "relatorios": [],
    "redes_de_petri": [],
    "modelagem": [],
    "codigos": [],
    "documentos": [],
}

GITIGNORE = """# Sistema operacional
.DS_Store
Thumbs.db

# Python
__pycache__/
*.pyc
.venv/

# Editores
.vscode/
.idea/

# Temporários
*.tmp
*.log
"""


def caminhos_folha():
    for pasta, subs in ESTRUTURA.items():
        if subs:
            for sub in subs:
                yield Path(pasta) / sub
        else:
            yield Path(pasta)


def montar_readme(nome):
    arvore = "\n".join(f"- `{p.as_posix()}/`" for p in caminhos_folha())
    return f"# {nome}\n\nDescrição do projeto.\n\n## Estrutura\n\n{arvore}\n"


def criar_arquivo(caminho, conteudo, simular):
    if caminho.exists():
        print(f"  já existe  {caminho.name}")
        return
    print(f"  criar      {caminho.name}")
    if not simular:
        caminho.write_text(conteudo, encoding="utf-8")


def main():
    ap = argparse.ArgumentParser(description="Cria a estrutura de pastas do repositório.")
    ap.add_argument("caminho", nargs="?", default=".", help="pasta do repositório (padrão: atual)")
    ap.add_argument("--simular", action="store_true", help="não cria nada, só mostra")
    args = ap.parse_args()

    base = Path(args.caminho).resolve()
    print(f"Repositório: {base}\n")

    for rel in caminhos_folha():
        pasta = base / rel
        existe = pasta.exists()
        print(f"  {'já existe ' if existe else 'criar     '} {rel.as_posix()}/")
        if not args.simular:
            pasta.mkdir(parents=True, exist_ok=True)
            gitkeep = pasta / ".gitkeep"
            if not any(p for p in pasta.iterdir() if p.name != ".gitkeep"):
                gitkeep.touch(exist_ok=True)

    print()
    criar_arquivo(base / "README.md", montar_readme(base.name), args.simular)
    criar_arquivo(base / ".gitignore", GITIGNORE, args.simular)

    print("\nPronto." if not args.simular else "\nSimulação concluída (nada foi criado).")


if __name__ == "__main__":
    main()