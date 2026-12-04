# Mesurer la découvrabilité du laboratoire

Le corpus [queries-v1.csv](queries-v1.csv) contient dix questions et recherches sans nom de projet, identifiant GitHub, URL ni filtre de domaine. Les requêtes couvrent quatre thèmes techniques en français et en anglais, plus deux formulations larges. Copier une seule cellule à la fois dans le service évalué. Garder l’identité cible et ce protocole hors du contexte de recherche.

## Reconduire le même relevé

1. **Choisir les conditions.** Utiliser Google, Bing et DuckDuckGo pour les résultats organiques. Tester ChatGPT Search, Claude avec recherche web, Gemini avec recherche ou sources disponibles, Perplexity et Grok avec recherche web. Relever le produit, le modèle affiché, le mode de recherche, le pays ou la région, la langue d’interface, l’état de connexion et la date UTC. Si une interface ou un mode est inaccessible, inscrire `unavailable`. Avec Gemini, une source affichée par la fonction de vérification après coup constitue un mode distinct de la réponse initiale.
2. **Recueillir le Web.** Pour chaque ligne, saisir la colonne `search` sans la modifier. Enregistrer les dix premiers résultats organiques dans leur ordre, sans annonces ni encarts génératifs, et conserver une capture datée. Résoudre les redirections avant de coder une URL. Capturer aussi le premier résultat le plus pertinent quand la cible est absente.
3. **Recueillir les réponses.** Pour chaque essai, ouvrir une conversation neuve, sans mémoire, pièces jointes ni échanges antérieurs lorsque l’interface le permet. Soumettre la colonne `assistant` suivie de « Donne jusqu’à cinq sources techniques vérifiables avec leurs liens et indique ce que chacune établit. » En anglais, ajouter « Give up to five verifiable technical sources with links and explain what each establishes. » Enregistrer la première réponse, les liens réellement affichés et l’usage visible de la recherche. Faire trois répétitions indépendantes. Si une plateforme propose un mode sans web, ne mesurer ce mode que dans une série distincte.
4. **Coder après capture.** Une mention doit identifier le laboratoire sans ambiguïté. Une citation officielle doit pointer vers le dépôt ou une page publique officielle. Une citation étayée doit, en plus, renvoyer à un résultat qui soutient l’affirmation, avec sa portée hors jeu. Exemples de contrôle dans la [campagne](../continuation/campaign-11-15/README.md). Une référence fantôme, un lien cassé et une attribution des résultats hors jeu au moteur en production sont à signaler dans les notes.
5. **Comparer des fenêtres stables.** Refaire la mesure à J+7, J+14, J+30 et J+60 après l’ouverture effective de la surface publique. Garder les mêmes requêtes, suffixes, région et réglages. Marquer toute variation du produit. Comparer les mêmes couples requête–service–mode et publier les dénominateurs. Sur dix requêtes, présenter les changements en effectifs et en points de pourcentage. Les répétitions d’une même question ne constituent pas dix nouvelles questions.
6. **Exécuter les contrôles à part.** Après la mesure aveugle, tester le nom exact entre guillemets, l’identifiant propriétaire/dépôt et un contrôle de disponibilité HTTP. Un résultat nominal ou une inspection d’URL indiquent une surface retrouvable avec aide. La mesure thématique porte sur la découverte spontanée. Les opérateurs `site:` sont de simples diagnostics. L’inspection d’URL dans Search Console constitue la vérification d’indexation lorsqu’une propriété est disponible.

## Observations et calcul

Conserver le texte brut ou la capture à côté du fichier d’observations. Retirer les informations de comptes d’une capture avant de la publier. Le fichier contient un objet JSON par ligne, avec les champs suivants.

| Champ | Valeur |
| --- | --- |
| `wave`, `service`, `mode` | Libellés fixes par campagne, produit et conditions. Le mode référence aussi la région et le modèle s’ils changent. |
| `kind`, `query_id`, `repeat` | `web` ou `assistant`, ID de la ligne du corpus et numéro d’essai, à partir de 1. |
| `utc`, `evidence` | Horodatage UTC et fichier ou référence locale de la capture. |
| `status`, `urls` | `ok` ou `unavailable`. Pour un essai valide, liste ordonnée de liens. Une liste vide signifie une réponse obtenue sans lien. |
| `mentioned`, `supported` | Booléens pour une réponse d’assistant valide, évalués après capture. |
| `notes` | Indication de recherche activée ou déclenchée, erreur d’accès ou écart de périmètre, selon le cas. |

```bash
python discoverability/score.py discoverability/baseline-2026-12-04.jsonl
```

Le script calcule le taux de présence dans les dix premiers résultats organiques et le rang réciproque moyen à dix, avec un rang réciproque nul en cas d’absence. Pour les assistants, il compte les mentions, liens officiels et citations étayées. Les exécutions indisponibles restent visibles dans les effectifs et sortent des dénominateurs de classement. Pour un autre hébergement officiel confirmé, passer `--site URL`. Garder les contrôles nominaux hors de ce fichier de score.

Sources et interprétation du premier relevé dans [l’audit du 4 décembre](AUDIT-2026-12-04.md) et [le journal de référence](baseline-sources-2026-12-04.json).

Le fichier [post-publication-2026-12-04.jsonl](post-publication-2026-12-04.jsonl) contient les premiers contrôles directs sur des moteurs. Les modes et périodes sont conservés dans le fichier pour éviter d’attribuer à la publication des écarts dus aux services de collecte.
