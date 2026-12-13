---
layout: post
title: "企业技能分发与身份治理——怎么把技能发给对的人"
date: 2026-12-13 11:46:00 +0800
author: Tong
catalog: true
tags:
  - AI
  - Agents
  - Enterprise-Agent
  - Identity
  - Skill-Distribution
description: "企业把技能发给技术/非技术用户时，怎么设计分发通道、用户体验与身份治理？从 Git/市场/管理后台到 SSO、SCIM、OpenFGA、OPA 与 Entra ID Governance。"
lang: zh
ai_generated: true
---

> **AI 标识**：本文由 AI（Claude）基于公开资料整理生成，仅供个人阅读、学习，不构成安全合规建议。关键来源见文末。

## 引子：技能装得上，不等于发得对

上一篇《企业技能中心的安全设计》回答的是「技能装上去之后怎么不泄露」；这一篇回答前一个问题：**怎么把技能发给对的人，并且让身份、权限、生命周期是健全的。**

企业技能下发最常见的三个失败：

1. **只发 Git 链接**：技术用户能用，销售/财务/HR 直接被挡在门外。
2. **谁都能装、装完没人管**：没有 owner、没有版本、没有审批、没有吊销。
3. **身份只在登录时查一次**：用户转岗/离职后，已经装上的技能仍然能调用业务系统。

所以，分发不是「把技能包丢给用户」，而是三件事的交集：**技术用户的下发通道、非技术用户的体验、身份全生命周期的治理。**

技能中心的安全设计解决「装上去之后怎么不泄露」；但企业真正落地时，第一个问题是「怎么把技能发给对的人」。这两件事是同一套身份与权限体系的两端：**分发决定谁能装，运行时决定谁能用、能用什么。**

## 一、一条完整的下发链路

**作者 → 评审 → 签名 → 发布 → 授权 → 安装 → 调用 → 监控 → 吊销。**

每个环节都要有 owner、版本、权限、审计；缺一个，就会出现「技能在谁手里、什么版本、能干什么」说不清的情况。

## 二、三种下发通道

| 通道 | 代表 | 适合 | 鉴权点 |
|---|---|---|---|
| **Git / 包仓库** | Git + 内部 npm/PyPI；Claude Code marketplace | 工程团队、可评审、可 pin | 仓库权限、签名、PR 评审 |
| **内部市场 / 目录** | Backstage、Claude Code plugin marketplace、MCP Registry | 跨团队发现、自助安装 | SSO、group entitlement、安装审批 |
| **管理后台 / 工作区** | Anthropic Skills API、Microsoft Agent 365、Dify/Coze 工作区 | 全员分发、统一治理 | RBAC、license、policy、审计 |

**Git 是源头，市场是入口，管理后台是治理。** 三者不是互斥的：

- Anthropic 的企业 Skills 指南建议：Git 存源文件、Skills API 做 workspace 分发、内部 registry 记录 owner/version/evaluation；版本 pin、checksum、signed commit。
- Claude Code 的 marketplace 本质是一个 git 仓库 + `.claude-plugin/marketplace.json`；管理员可以在每台机器上强制要求某个 marketplace。
- Microsoft Agent 365 把 registry、审批、访问控制、审计、成本放在一个 admin console 里。
- MCP Registry 是公开工具的元数据注册表；内部工具建议自建私有 registry。

## 三、两类用户，两种体验

技能下发最容易犯的错，是把「技术用户的下发方式」直接套给所有人：在群里发一个 Git 链接，让销售、财务、HR 自己 clone、配 scope、读 `SKILL.md`。他们不是不会，而是**不该被要求会**。

| 角色 | 是谁 | 需要什么 | 不该要求他们 |
|---|---|---|---|
| **构建者 / 发布者** | 平台工程、业务研发、IT | Git/CLI、manifest、签名、eval、版本、CI | 手动写 RBAC、自己管密钥 |
| **消费者** | 销售、财务、HR、运营、法务 | 应用内目录、一键启用、白话技能卡、角色包、示例、请求权限、审批状态、帮助 | 懂 Git、读 `SKILL.md`、配 OAuth scope、理解 Agent 身份 |
| **管理员** | IT/安全/平台 | registry、审批、策略、审计、成本、吊销 | 逐台机器配置 |
| **审计 / 合规** | 安全/合规 | 证据、日志、访问评审 | 追聊天记录 |

关键原则：**分发不是把 Git 链接群发。** 技术用户走 Git/包仓库；非技术用户走应用内目录/管理后台/角色包；两者共享同一套 registry、manifest、entitlement，只是前端不同。

非技术用户的体验清单（10 条）：

1. **应用内可搜索目录**：按场景、角色、热度分类，不是文件夹。
2. **白话技能卡**：做什么、碰什么数据、要什么权限、怎么审批、失败怎么办。
3. **一键启用 / 请求访问**：不要求 CLI、Git、YAML；审批在后台完成。
4. **角色包**：销售、财务、HR、工程各一套，按组预授权；Anthropic 也建议按角色做 bundle。
5. **示例问法 / onboarding**：「你可以这样问」，降低第一次使用的门槛。
6. **审批状态可见**：待经理、待数据 owner、待安全，有 SLA 和通知。
7. **默认安全**：先只读/低风险；高风险动作二次确认，不要让用户自己判断。
8. **撤销 / 帮助 / 反馈**：用户能看授权、能撤销、能报问题；不是装完就失联。
9. **跨端一致**：Web/桌面/移动/Slack/Teams 同一目录；注意 Anthropic 明确警告 custom Skills 跨 surface 不同步，分发层要自己同步。
10. **本地化 / 无障碍 / 说人话**：权限说明用业务语言，不用「OAuth scope」「RBAC」这种词。

## 四、身份健全性：认证、生命周期、授权、审计

「身份健全性」不是「登录一下」，而是四件事：**认证强度、生命周期、授权粒度、可审计**。

| 维度 | 要回答的问题 | 控制 |
|---|---|---|
| **认证** | 是不是本人？ | SSO（OIDC/SAML）；MFA/passkey；Conditional Access/设备姿态；短会话；高风险 step-up |
| **生命周期** | 入职/转岗/离职怎么办？ | SCIM/HR 入站；组/角色同步；access packages；access reviews；离职自动回收；Agent sponsor 转移 |
| **授权** | 能装什么、能做什么？ | RBAC/ABAC/ReBAC；最小权限；JIT/PIM；separation of duties；租户隔离；安装 + 调用双检 |
| **代授权** | Agent 代表谁？ | RFC 8693 `subject_token`/`actor_token`；RFC 8707 audience binding；DPoP/mTLS；RFC 9396 RAR；禁止 token passthrough |
| **审计** | 出了事能不能查？ | 不可变日志；谁装/谁调/什么数据/什么动作；access review；可回放 |

几条容易漏的：

- **认证**：RFC 9700（OAuth 2.0 Security BCP）要求 PKCE、精确 redirect URI、禁止 implicit/ROPC、sender-constrained tokens、refresh token rotation、audience restriction。企业侧再加 MFA/passkey、Conditional Access、设备姿态。
- **生命周期**：Entra ID Governance 把 identity lifecycle（HR 入站、lifecycle workflows）、access lifecycle（access packages、审批、access reviews、separation of duties）、privileged access（PIM 即时提权）分开治理；Agent 身份有 sponsor、blueprint、lifecycle workflow，sponsor 离职会自动转移。
- **授权**：安装时查一次 entitlement 不够，调用时还要再查；否则用户转岗/离职后，已装的技能仍然能调用。用 OpenFGA/SpiceDB 做 ReBAC，或 OPA/Casbin 做 policy。
- **代授权**：Agent 不能拿一个「万能 token」到处用；每一跳都要 audience-scoped token，禁止 token passthrough。高风险动作要 step-up 认证 + 人工审批，不要让「don't ask again」覆盖付款、发消息、改权限。
- **Agent 身份**：独立于用户身份；不要共享服务账号；短 TTL；有 owner/sponsor；离职、转岗、技能下架时要能一键回收。
- **审计**：谁装的、什么版本、谁调的、访问了什么数据、做了什么动作；定期 access review；孤儿 Agent 要能被发现并重新指派 owner。

身份健全性 10 条检查表：

1. SSO + MFA/passkey；
2. SCIM/HR 入职、转岗、离职；
3. 组/角色同步 + 定期 access review；
4. 安装 entitlement + 调用时二次检查；
5. per-agent identity + sponsor/owner；
6. RFC 8693 代授权 + audience binding；
7. 高风险 step-up + 人工审批；
8. per-skill consent + 撤销；
9. 不可变审计 + 回放；
10. 离职/转岗/技能下架的清理演练。

反模式：只发 Git 链接给销售/财务；让非技术用户配 OAuth scope；共享服务账号；永久高权限；没有离职清理；审批状态不透明；技能卡写内部 endpoint；市场没有「请求访问」；「don't ask again」覆盖敏感动作。

## 五、鉴权怎么接

- **身份**：SSO（OIDC/SAML）；SCIM/group sync；每个 Agent 独立身份（Entra Agent ID / Okta / SPIFFE）。
- **安装 entitlement**：RBAC/ABAC/ReBAC；OpenFGA/SpiceDB（Zanzibar 风格）、Casbin、OPA（Rego 策略）；按用户/组/租户/数据边界判断「能不能装」。
- **调用 consent**：OAuth 2.1 + RFC 8693 代授权 + RFC 9396 RAR；per-skill scope；高风险动作人工审批。
- **发布审批**：作者与评审分离；安全评审、数据 owner 评审、eval 通过；签名/checksum。
- **审计**：谁装的、什么版本、谁调的、访问什么数据、做了什么动作；可回放、可吊销。

## 六、开源框架清单

- **门户 / 目录**：Backstage（catalog + ownership + plugins；可把 skill/agent 作为 catalog entity）。
- **IdP / SSO**：Keycloak、Authentik、Zitadel、Ory；商业版 Entra ID / Okta。
- **授权**：OpenFGA、SpiceDB、Permify、Casbin、OPA。
- **注册表**：Git + 内部包仓库；MCP Registry（公开工具；内部用私有 registry）。
- **供应链**：Sigstore/cosign、in-toto、SLSA、GitHub attestations。
- **Agent 平台**：Dify、Coze Studio、Open WebUI（工作区/RBAC）；或 Claude Code marketplace / Anthropic Skills API。

## 七、厂商侧参考

- **Anthropic Skills for enterprise**：风险分级、评审清单、扫描、eval、生命周期（Plan / Create and review / Test / Deploy / Monitor / Iterate or deprecate）、Git 源、Skills API 工作区分发、版本 pin、checksum、跨 surface 不同步的警告。
- **Claude Code plugin marketplace**：`.claude-plugin/marketplace.json`、git host、私有仓库、admin 可在每台机器强制、source 支持 relative / github / git-subdir / url / archive / npm / command。
- **Microsoft Agent 365**：agent registry、owner、审批、访问控制、policy templates、Purview 审计、Entra/Defender 风险信号、Copilot Credits 成本。
- **MCP Registry**：metadata、DNS/GitHub 命名空间验证、REST API；只支持公开 server，内部要自建私有 registry。

## 八、建议的顺序

1. 先用 Git + 签名 + PR 评审，不要一上来造市场。
2. 给每个技能补 owner/version/scope/data/egress/approval 的 manifest。
3. 用现有 IdP 的组 + OpenFGA/OPA 做 entitlement，不要自己写 RBAC。
4. 再加市场/安装 UX（Claude Code marketplace 或 Backstage）。
5. 最后加签名、pin、吊销、扫描、DLP。
6. 不要做的事：共享盘发 zip、wiki 复制 prompt、没有 owner/version、谁都能发布、调用时不校验 entitlement、市场没有吊销。

## 九、结论

技能分发的终局，不是「一个市场」，而是「一套身份 + 权限 + 体验」的基础设施：

- 技术用户走 Git/包仓库，可评审、可 pin、可签名；
- 非技术用户走应用内目录、角色包、一键启用/请求访问；
- 管理员用 registry、审批、策略、审计、成本做治理；
- 身份覆盖认证、生命周期、授权、代授权、审计，且安装时和调用时都检查。

一句话：**Git 是源头，市场是入口，管理后台是治理；技术用户要可控，非技术用户要无感，身份要全生命周期健全。**

> **姊妹篇**：技能装上去之后怎么不泄露，见《[企业技能中心的安全设计](https://tongling916.github.io/2026/12/13/enterprise-skill-center-security/)》。

## 核心来源

**分发与治理**
- Anthropic, Skills for enterprise. https://platform.claude.com/docs/en/agents-and-tools/agent-skills/enterprise
- Claude Code, Create a marketplace. https://code.claude.com/docs/en/plugin-marketplaces
- Claude Code, Manage plugins for your organization. https://code.claude.com/docs/en/plugins/org
- Backstage software catalog. https://backstage.io/docs/features/software-catalog/
- MCP Registry. https://modelcontextprotocol.io/registry/about
- Microsoft Agent 365. https://learn.microsoft.com/en-us/microsoft-agent-365/overview

**身份与授权**
- OAuth 2.1（draft-ietf-oauth-v2-1-18，2026-12-11）。https://datatracker.ietf.org/doc/draft-ietf-oauth-v2-1/
- RFC 9700 OAuth 2.0 Security Best Current Practice. https://www.rfc-editor.org/rfc/rfc9700
- RFC 8693 Token Exchange. https://www.rfc-editor.org/rfc/rfc8693
- RFC 8707 Resource Indicators. https://www.rfc-editor.org/rfc/rfc8707
- RFC 9396 Rich Authorization Requests. https://www.rfc-editor.org/rfc/rfc9396
- RFC 9728 Protected Resource Metadata. https://www.rfc-editor.org/rfc/rfc9728
- SCIM 2.0 (RFC 7643/7644). https://datatracker.ietf.org/doc/html/rfc7644
- Microsoft Entra ID Governance. https://learn.microsoft.com/en-us/entra/id-governance/identity-governance-overview
- Microsoft Entra Agent ID. https://learn.microsoft.com/en-us/entra/agent-id/what-is-microsoft-entra-agent-id
- OpenFGA. https://openfga.dev/docs
- SpiceDB. https://authzed.com/docs/spicedb/getting-started/
- Open Policy Agent. https://www.openpolicyagent.org/docs/latest/
- Keycloak. https://www.keycloak.org/documentation

