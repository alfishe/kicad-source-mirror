<?xml version="1.0" encoding="utf-8"?>
<!DOCTYPE eagle SYSTEM "eagle.dtd">
<!-- One module placed twice -->
<eagle version="9.6.2">
<drawing>
<layers>
<layer number="91" name="Nets" color="2" fill="1" visible="yes" active="yes"/>
<layer number="92" name="Busses" color="1" fill="1" visible="yes" active="yes"/>
<layer number="94" name="Symbols" color="4" fill="1" visible="yes" active="yes"/>
<layer number="95" name="Names" color="7" fill="1" visible="yes" active="yes"/>
<layer number="96" name="Values" color="7" fill="1" visible="yes" active="yes"/>
</layers>
<schematic>
<libraries>
<library name="fix">
<packages>
<package name="R0805">
<smd name="1" x="-1" y="0" dx="1.2" dy="1.4" layer="1"/>
<smd name="2" x="1" y="0" dx="1.2" dy="1.4" layer="1"/>
<text x="0" y="1.5" size="1" layer="25">&gt;NAME</text>
<wire x1="-0.5" y1="0.6" x2="0.5" y2="0.6" width="0.127" layer="21"/>
</package>
<package name="DIP4">
<pad name="1" x="-1.27" y="-3.81" drill="0.8" diameter="0" shape="square"/>
<pad name="2" x="1.27" y="-3.81" drill="0.8" diameter="0"/>
<pad name="3" x="1.27" y="3.81" drill="0.8" diameter="1.6"/>
<pad name="4" x="-1.27" y="3.81" drill="0.8" shape="long" rot="R90"/>
</package>
</packages>
<symbols>
<symbol name="R">
<wire x1="-2.54" y1="-0.889" x2="2.54" y2="-0.889" width="0.254" layer="94"/>
<wire x1="2.54" y1="0.889" x2="-2.54" y2="0.889" width="0.254" layer="94"/>
<text x="-3.81" y="1.4986" size="1.778" layer="95">&gt;NAME</text>
<text x="-3.81" y="-3.302" size="1.778" layer="96">&gt;VALUE</text>
<pin name="1" x="-5.08" y="0" visible="off" length="short" direction="pas" swaplevel="1"/>
<pin name="2" x="5.08" y="0" visible="off" length="short" direction="pas" swaplevel="1" rot="R180"/>
</symbol>
<symbol name="BUF">
<wire x1="-2.54" y1="2.54" x2="2.54" y2="0" width="0.254" layer="94"/>
<wire x1="2.54" y1="0" x2="-2.54" y2="-2.54" width="0.254" layer="94"/>
<wire x1="-2.54" y1="-2.54" x2="-2.54" y2="2.54" width="0.254" layer="94"/>
<text x="0" y="3" size="1.778" layer="95">&gt;NAME</text>
<pin name="I" x="-5.08" y="0" length="short" direction="in"/>
<pin name="O" x="5.08" y="0" length="short" direction="out" rot="R180"/>
</symbol>
<symbol name="PWRN">
<text x="0" y="0" size="1.778" layer="95">&gt;NAME</text>
<pin name="VCC" x="0" y="7.62" length="middle" direction="pwr" rot="R270"/>
<pin name="GND" x="0" y="-7.62" length="middle" direction="pwr" rot="R90"/>
</symbol>
<symbol name="GND">
<wire x1="-1.905" y1="0" x2="1.905" y2="0" width="0.254" layer="94"/>
<text x="-2.54" y="-2.54" size="1.778" layer="96">&gt;VALUE</text>
<pin name="GND" x="0" y="2.54" visible="off" length="short" direction="sup" rot="R270"/>
</symbol>
</symbols>
<devicesets>
<deviceset name="R" prefix="R" uservalue="yes">
<gates>
<gate name="G$1" symbol="R" x="0" y="0"/>
</gates>
<devices>
<device name="" package="R0805">
<connects>
<connect gate="G$1" pin="1" pad="1"/>
<connect gate="G$1" pin="2" pad="2"/>
</connects>
<technologies><technology name=""/></technologies>
</device>
</devices>
</deviceset>
<deviceset name="BUF2" prefix="IC">
<gates>
<gate name="A" symbol="BUF" x="0" y="0"/>
<gate name="P" symbol="PWRN" x="20" y="0" addlevel="request"/>
</gates>
<devices>
<device name="" package="DIP4">
<connects>
<connect gate="A" pin="I" pad="1"/>
<connect gate="A" pin="O" pad="2"/>
<connect gate="P" pin="GND" pad="4"/>
<connect gate="P" pin="VCC" pad="3"/>
</connects>
<technologies><technology name=""/></technologies>
</device>
</devices>
</deviceset>
<deviceset name="GND" prefix="SUPPLY">
<gates>
<gate name="1" symbol="GND" x="0" y="0"/>
</gates>
<devices>
<device name="">
<technologies><technology name=""/></technologies>
</device>
</devices>
</deviceset>
</devicesets>
</library>
</libraries>
<modules>
<module name="SUB" prefix="" dx="20.32" dy="10.16">
<ports>
<port name="P" side="left" coord="0" direction="io"/>
</ports>
<parts>
<part name="R1" library="fix" deviceset="R" device="" value="100"/>
</parts>
<sheets>
<sheet>
<instances>
<instance part="R1" gate="G$1" x="20.32" y="20.32"/>
</instances>
<nets>
<net name="P" class="0">
<segment>
<pinref part="R1" gate="G$1" pin="1"/>
<wire x1="15.24" y1="20.32" x2="10.16" y2="20.32" width="0.1524" layer="91"/>
<label x="10.16" y="20.32" size="1.778" layer="95"/>
</segment>
</net>
<net name="Q" class="0">
<segment>
<pinref part="R1" gate="G$1" pin="2"/>
<wire x1="25.4" y1="20.32" x2="30.48" y2="20.32" width="0.1524" layer="91"/>
</segment>
</net>
</nets>
</sheet>
</sheets>
</module>
</modules>
<parts>
<part name="R1" library="fix" deviceset="R" device="" value="1k"/>
</parts>
<sheets>
<sheet>
<moduleinsts>
<moduleinst name="M1" module="SUB" x="50.8" y="50.8"/>
<moduleinst name="M2" module="SUB" x="101.6" y="50.8" offset="100"/>
</moduleinsts>
<instances>
<instance part="R1" gate="G$1" x="20.32" y="50.8"/>
</instances>
<nets>
<net name="A" class="0">
<segment>
<pinref part="R1" gate="G$1" pin="2"/>
<wire x1="25.4" y1="50.8" x2="35.56" y2="50.8" width="0.1524" layer="91"/>
<portref moduleinst="M1" port="P"/>
<wire x1="35.56" y1="50.8" x2="35.56" y2="30.48" width="0.1524" layer="91"/>
<wire x1="35.56" y1="30.48" x2="86.36" y2="30.48" width="0.1524" layer="91"/>
<wire x1="86.36" y1="30.48" x2="86.36" y2="50.8" width="0.1524" layer="91"/>
<portref moduleinst="M2" port="P"/>
</segment>
</net>
</nets>
</sheet>
</sheets>
</schematic>
</drawing>
</eagle>
