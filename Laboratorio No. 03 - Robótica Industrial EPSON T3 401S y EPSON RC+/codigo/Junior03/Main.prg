Function main
    Motor On
    Power High
    Tool 1
    Speed 100
    Accel 100, 100
    Off DO_09
    Pallet 1, Origin, PointX, PointY, 6, 5

    ' Huevo 1 = CAD_3. Huevo 2 = CAD_2.
    Call MoverHuevo(1, 1, 9)
    Call MoverHuevo(2, 30, 17)
    Call MoverHuevo(1, 9, 5)
    Call MoverHuevo(2, 17, 6)
    Call MoverHuevo(1, 5, 18)
    Call MoverHuevo(2, 6, 10)
    Call MoverHuevo(1, 18, 29)
    Call MoverHuevo(2, 10, 2)
    Call MoverHuevo(1, 29, 21)
    Call MoverHuevo(2, 2, 13)
    Call MoverHuevo(1, 21, 25)
    Call MoverHuevo(2, 13, 26)
    Call MoverHuevo(1, 25, 14)
    Call MoverHuevo(2, 26, 22)
    Call MoverHuevo(1, 14, 3)
    Call MoverHuevo(2, 22, 11)
    Call MoverHuevo(1, 3, 7)
    Call MoverHuevo(2, 11, 24)
    Call MoverHuevo(1, 7, 20)
    Call MoverHuevo(2, 24, 28)
    Call MoverHuevo(1, 20, 16)
    Call MoverHuevo(2, 28, 15)
    Call MoverHuevo(1, 16, 27)
    Call MoverHuevo(2, 15, 19)
    Call MoverHuevo(1, 27, 23)
    Call MoverHuevo(2, 19, 8)
    Call MoverHuevo(1, 23, 12)
    Call MoverHuevo(2, 8, 4)
    Home
Fend

Function MoverHuevo(huevo As Integer, salida As Integer, destino As Integer)
	Print "Huevo ", huevo, "  Recoger en ", salida, "  Dejar en ", destino
    Jump Pallet(1, salida)
    On DO_09
    If huevo = 1 Then
        SimSet Junior.Pick, CAD_3, 1
    Else
        SimSet Junior.Pick, CAD_2, 1
    EndIf
    Wait 1

    Jump Pallet(1, destino)
    Off DO_09
    If huevo = 1 Then
        SimSet Junior.Place, CAD_3
    Else
        SimSet Junior.Place, CAD_2
    EndIf
    Wait 1
Fend

